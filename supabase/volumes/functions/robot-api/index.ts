// robot-api — the robot's gateway into Supabase. The robot holds one credential
// (SUPABASE_KEY, rb_<32 hex>) and this function resolves the owning account from it.
//
// Two deliberate differences from the hosted edition:
//   1. Storage prefix is `${user_id}/` only, not `${user_id}/${robot_id}/`: a
//      self-hosted stack serves a single robot. user_id must stay first -- the
//      storage policies in migrations/003 authorise on foldername(name)[1].
//   2. Only /upload and /data are served; bot_yolo uses no others.
import "jsr:@supabase/functions-js/edge-runtime.d.ts";
import { createClient } from "jsr:@supabase/supabase-js@2";

const corsHeaders = {
  "Access-Control-Allow-Origin": "*",
  "Access-Control-Allow-Headers": "authorization, x-robot-api-key, content-type, x-upsert",
  "Access-Control-Allow-Methods": "POST, GET, OPTIONS",
};

// Whitelist: a leaked key cannot write anywhere else in the schema.
// Matches the frontend edition's robot-api. Today only bot_yolo writes here
// (yolo_data); maps_data and sound_clips are the two other robot-authored
// tables the frontend reads, so a mapping run can post its record without a
// second credential path. Everything else stays refused.
const ALLOWED_TABLES = ["yolo_data", "maps_data", "sound_clips"];

async function hashKey(key: string): Promise<string> {
  const data = new TextEncoder().encode(key);
  const hash = await crypto.subtle.digest("SHA-256", data);
  return Array.from(new Uint8Array(hash)).map((b) => b.toString(16).padStart(2, "0")).join("");
}

function jsonResponse(data: object, status = 200) {
  return new Response(JSON.stringify(data), {
    status,
    headers: { ...corsHeaders, "Content-Type": "application/json" },
  });
}

async function authenticate(req: Request) {
  const apiKey = req.headers.get("x-robot-api-key");
  if (!apiKey) return { error: jsonResponse({ error: "Missing API key", code: "MISSING_KEY" }, 401) };
  if (!apiKey.match(/^rb_[a-f0-9]{32}$/)) {
    return { error: jsonResponse({ error: "Invalid API key format", code: "INVALID_FORMAT" }, 401) };
  }

  // service_role stays server-side; SUPABASE_URL points at kong:8000 internally.
  const supabase = createClient(
    Deno.env.get("SUPABASE_URL") ?? "",
    Deno.env.get("SUPABASE_SERVICE_ROLE_KEY") ?? "",
    { auth: { autoRefreshToken: false, persistSession: false } },
  );

  const keyHash = await hashKey(apiKey);
  const { data: keyData, error: keyError } = await supabase
    .from("robot_api_keys")
    .select("id, robot_id, user_id")
    .eq("key_hash", keyHash)
    .is("revoked_at", null)
    .single();

  if (keyError || !keyData) {
    return { error: jsonResponse({ error: "Invalid or revoked API key", code: "INVALID_KEY" }, 401) };
  }

  // user_id is denormalised, so confirm it still agrees with the robot's owner.
  const { data: robot } = await supabase
    .from("robots")
    .select("id, name, user_id")
    .eq("id", keyData.robot_id)
    .single();

  if (!robot || robot.user_id !== keyData.user_id) {
    return { error: jsonResponse({ error: "Robot not found or access denied", code: "ROBOT_NOT_FOUND" }, 403) };
  }

  // Fire-and-forget: not worth delaying an upload for.
  supabase.from("robot_api_keys").update({ last_used_at: new Date().toISOString() }).eq("id", keyData.id);

  return { supabase, keyData, robot };
}

async function handleDbOperation(supabase: any, body: any, keyData: { user_id: string; robot_id: string }) {
  const {
    table,
    data: rowData,
    action = "insert",
    on_conflict,
    ignore_duplicates,
    columns = "*",
    filters = {},
    limit = 100,
  } = body;

  if (!table || !ALLOWED_TABLES.includes(table)) {
    return jsonResponse(
      { error: "Invalid or unauthorized table", code: "INVALID_TABLE", allowed_tables: ALLOWED_TABLES },
      400,
    );
  }

  if (action === "select") {
    let query = supabase.from(table).select(columns).eq("user_id", keyData.user_id).limit(limit);
    for (const [k, v] of Object.entries(filters)) query = query.eq(k, v);
    const { data, error } = await query;
    if (error) return jsonResponse({ error: "Select failed", details: error.message, code: "SELECT_FAILED" }, 500);
    return jsonResponse({ success: true, data, count: data?.length || 0, robot_id: keyData.robot_id, user_id: keyData.user_id });
  }

  if (!rowData) return jsonResponse({ error: "No data provided", code: "NO_DATA" }, 400);

  // Ownership is decided here; a user_id from the request is ignored.
  const rows = (Array.isArray(rowData) ? rowData : [rowData]).map((r: any) => ({
    ...r,
    user_id: keyData.user_id,
  }));

  if (action === "insert") {
    const { data, error } = await supabase.from(table).insert(rows).select();
    if (error) return jsonResponse({ error: "Insert failed", details: error.message, code: "INSERT_FAILED" }, 500);
    return jsonResponse({ success: true, data, robot_id: keyData.robot_id, user_id: keyData.user_id });
  }

  if (action === "upsert") {
    const { data, error } = await supabase
      .from(table)
      .upsert(rows, { onConflict: on_conflict, ignoreDuplicates: ignore_duplicates || false })
      .select();
    if (error) return jsonResponse({ error: "Upsert failed", details: error.message, code: "UPSERT_FAILED" }, 500);
    return jsonResponse({ success: true, data, robot_id: keyData.robot_id, user_id: keyData.user_id });
  }

  return jsonResponse({ error: "Invalid action", code: "INVALID_ACTION", allowed: ["insert", "upsert", "select"] }, 400);
}

Deno.serve(async (req) => {
  if (req.method === "OPTIONS") return new Response(null, { headers: corsHeaders });

  try {
    const auth = await authenticate(req);
    if ("error" in auth) return auth.error;
    const { supabase, keyData, robot } = auth;

    const url = new URL(req.url);
    const operation = url.pathname.split("/").filter(Boolean).pop();

    if (operation === "upload" && req.method === "POST") {
      const contentType = req.headers.get("content-type") || "";
      if (!contentType.includes("multipart/form-data")) {
        return jsonResponse({ error: "Expected multipart/form-data", code: "INVALID_CONTENT_TYPE" }, 400);
      }

      const formData = await req.formData();
      const file = formData.get("file") as File;
      const bucket = (formData.get("bucket") as string) || "robot-uploads";
      const customPath = formData.get("path") as string;

      if (!file) return jsonResponse({ error: "No file provided", code: "NO_FILE" }, 400);

      // the caller controls this string
      const safePath = customPath ? customPath.replace(/\.\./g, "").replace(/^\//, "") : file.name;
      const storagePath = `${keyData.user_id}/${safePath}`;

      const { data: uploadData, error: uploadError } = await supabase.storage
        .from(bucket)
        .upload(storagePath, file, { contentType: file.type, upsert: true });
      if (uploadError) {
        return jsonResponse({ error: "Upload failed", details: uploadError.message, code: "UPLOAD_FAILED" }, 500);
      }

      // authoritative: the client stores this as yolo_data.image_link
      return jsonResponse({
        success: true,
        path: uploadData.path,
        bucket,
        robot_id: keyData.robot_id,
        robot_name: robot.name,
        user_id: keyData.user_id,
      });
    }

    if (operation === "data" && req.method === "POST") {
      return await handleDbOperation(supabase, await req.json(), keyData);
    }

    // credential check: reports who the key authenticates as, writes nothing
    if (req.method === "GET") {
      return jsonResponse({
        success: true,
        robot_id: keyData.robot_id,
        robot_name: robot.name,
        user_id: keyData.user_id,
        endpoints: { upload: "POST /robot-api/upload", data: "POST /robot-api/data" },
      });
    }

    return jsonResponse({ error: "Unknown endpoint", code: "UNKNOWN_ENDPOINT" }, 404);
  } catch (error) {
    console.error("Error:", error);
    return jsonResponse({ error: "Internal server error", code: "INTERNAL_ERROR" }, 500);
  }
});
