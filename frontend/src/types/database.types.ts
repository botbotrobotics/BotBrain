export type Json =
  | string
  | number
  | boolean
  | null
  | { [key: string]: Json | undefined }
  | Json[]

export type Database = {
  // Allows to automatically instantiate createClient with right options
  // instead of createClient<Database, { PostgrestVersion: 'XX' }>(URL, KEY)
  __InternalSupabase: {
    PostgrestVersion: "14.5"
  }
  graphql_public: {
    Tables: {
      [_ in never]: never
    }
    Views: {
      [_ in never]: never
    }
    Functions: {
      graphql: {
        Args: {
          extensions?: Json
          operationName?: string
          query?: string
          variables?: Json
        }
        Returns: Json
      }
    }
    Enums: {
      [_ in never]: never
    }
    CompositeTypes: {
      [_ in never]: never
    }
  }
  public: {
    Tables: {
      audit_logs: {
        Row: {
          created_at: string
          event_action: string
          event_details: Json | null
          event_type: string
          id: string
          ip_address: unknown
          robot_id: string | null
          robot_name: string | null
          user_agent: string | null
          user_id: string
        }
        Insert: {
          created_at?: string
          event_action: string
          event_details?: Json | null
          event_type: string
          id?: string
          ip_address?: unknown
          robot_id?: string | null
          robot_name?: string | null
          user_agent?: string | null
          user_id: string
        }
        Update: {
          created_at?: string
          event_action?: string
          event_details?: Json | null
          event_type?: string
          id?: string
          ip_address?: unknown
          robot_id?: string | null
          robot_name?: string | null
          user_agent?: string | null
          user_id?: string
        }
        Relationships: [
          {
            foreignKeyName: "audit_logs_robot_id_fkey"
            columns: ["robot_id"]
            isOneToOne: false
            referencedRelation: "robots"
            referencedColumns: ["id"]
          },
        ]
      }
      bridge_config: {
        Row: {
          key: string
          updated_at: string
          value: string
        }
        Insert: {
          key: string
          updated_at?: string
          value: string
        }
        Update: {
          key?: string
          updated_at?: string
          value?: string
        }
        Relationships: []
      }
      dashboard_layouts: {
        Row: {
          created_at: string | null
          description: string | null
          id: string
          is_favorite: boolean | null
          is_public: boolean | null
          layout_data: Json
          name: string
          updated_at: string | null
          user_id: string | null
        }
        Insert: {
          created_at?: string | null
          description?: string | null
          id?: string
          is_favorite?: boolean | null
          is_public?: boolean | null
          layout_data: Json
          name: string
          updated_at?: string | null
          user_id?: string | null
        }
        Update: {
          created_at?: string | null
          description?: string | null
          id?: string
          is_favorite?: boolean | null
          is_public?: boolean | null
          layout_data?: Json
          name?: string
          updated_at?: string | null
          user_id?: string | null
        }
        Relationships: []
      }
      db_data: {
        Row: {
          brain_id: string
          created_at: string
          id: number
          map_id: string
          map_link: string
          map_name: string
          robot_type: string
          session_id: string
          updated_at: string | null
          user_id: string
        }
        Insert: {
          brain_id: string
          created_at?: string
          id?: number
          map_id: string
          map_link: string
          map_name: string
          robot_type: string
          session_id: string
          updated_at?: string | null
          user_id: string
        }
        Update: {
          brain_id?: string
          created_at?: string
          id?: number
          map_id?: string
          map_link?: string
          map_name?: string
          robot_type?: string
          session_id?: string
          updated_at?: string | null
          user_id?: string
        }
        Relationships: []
      }
      flow_deployments: {
        Row: {
          created_at: string
          enabled: boolean
          flow_id: string | null
          id: string
          last_run_at: string | null
          last_synced_at: string | null
          name: string
          robot_id: string
          snapshot: Json
          status: string
          timezone: string
          triggers: Json
          updated_at: string
          user_id: string
          version: number
        }
        Insert: {
          created_at?: string
          enabled?: boolean
          flow_id?: string | null
          id?: string
          last_run_at?: string | null
          last_synced_at?: string | null
          name: string
          robot_id: string
          snapshot: Json
          status?: string
          timezone?: string
          triggers?: Json
          updated_at?: string
          user_id: string
          version?: number
        }
        Update: {
          created_at?: string
          enabled?: boolean
          flow_id?: string | null
          id?: string
          last_run_at?: string | null
          last_synced_at?: string | null
          name?: string
          robot_id?: string
          snapshot?: Json
          status?: string
          timezone?: string
          triggers?: Json
          updated_at?: string
          user_id?: string
          version?: number
        }
        Relationships: [
          {
            foreignKeyName: "flow_deployments_flow_id_fkey"
            columns: ["flow_id"]
            isOneToOne: false
            referencedRelation: "flow_missions"
            referencedColumns: ["id"]
          },
          {
            foreignKeyName: "flow_deployments_robot_id_fkey"
            columns: ["robot_id"]
            isOneToOne: false
            referencedRelation: "robots"
            referencedColumns: ["id"]
          },
        ]
      }
      flow_missions: {
        Row: {
          connections: Json
          created_at: string | null
          description: string | null
          id: string
          is_public: boolean
          name: string
          nodes: Json
          updated_at: string | null
          user_id: string
        }
        Insert: {
          connections?: Json
          created_at?: string | null
          description?: string | null
          id?: string
          is_public?: boolean
          name: string
          nodes?: Json
          updated_at?: string | null
          user_id: string
        }
        Update: {
          connections?: Json
          created_at?: string | null
          description?: string | null
          id?: string
          is_public?: boolean
          name?: string
          nodes?: Json
          updated_at?: string | null
          user_id?: string
        }
        Relationships: []
      }
      flow_runs: {
        Row: {
          completed_nodes: number | null
          created_at: string | null
          deployment_id: string | null
          duration_ms: number | null
          ended_at: string | null
          error: string | null
          failed_nodes: number | null
          flow_id: string | null
          flow_name: string
          flow_snapshot: Json
          id: string
          map_image_url: string | null
          metrics_delta: Json | null
          metrics_end: Json | null
          metrics_start: Json | null
          node_logs: Json
          robot_address: string | null
          robot_id: string | null
          robot_name: string | null
          run_id: string
          source: string
          started_at: string
          status: string
          total_nodes: number | null
          trigger: string | null
          updated_at: string | null
          user_id: string
        }
        Insert: {
          completed_nodes?: number | null
          created_at?: string | null
          deployment_id?: string | null
          duration_ms?: number | null
          ended_at?: string | null
          error?: string | null
          failed_nodes?: number | null
          flow_id?: string | null
          flow_name: string
          flow_snapshot: Json
          id?: string
          map_image_url?: string | null
          metrics_delta?: Json | null
          metrics_end?: Json | null
          metrics_start?: Json | null
          node_logs?: Json
          robot_address?: string | null
          robot_id?: string | null
          robot_name?: string | null
          run_id: string
          source?: string
          started_at: string
          status?: string
          total_nodes?: number | null
          trigger?: string | null
          updated_at?: string | null
          user_id: string
        }
        Update: {
          completed_nodes?: number | null
          created_at?: string | null
          deployment_id?: string | null
          duration_ms?: number | null
          ended_at?: string | null
          error?: string | null
          failed_nodes?: number | null
          flow_id?: string | null
          flow_name?: string
          flow_snapshot?: Json
          id?: string
          map_image_url?: string | null
          metrics_delta?: Json | null
          metrics_end?: Json | null
          metrics_start?: Json | null
          node_logs?: Json
          robot_address?: string | null
          robot_id?: string | null
          robot_name?: string | null
          run_id?: string
          source?: string
          started_at?: string
          status?: string
          total_nodes?: number | null
          trigger?: string | null
          updated_at?: string | null
          user_id?: string
        }
        Relationships: [
          {
            foreignKeyName: "flow_runs_deployment_id_fkey"
            columns: ["deployment_id"]
            isOneToOne: false
            referencedRelation: "flow_deployments"
            referencedColumns: ["id"]
          },
          {
            foreignKeyName: "flow_runs_robot_id_fkey"
            columns: ["robot_id"]
            isOneToOne: false
            referencedRelation: "robots"
            referencedColumns: ["id"]
          },
        ]
      }
      maps_data: {
        Row: {
          brain_id: string
          created_at: string | null
          db_name: string
          db_path: string
          id: string
          img_path: string
          robot_type: string | null
          session_id: string | null
          status: string
          user_id: string
        }
        Insert: {
          brain_id: string
          created_at?: string | null
          db_name: string
          db_path: string
          id?: string
          img_path: string
          robot_type?: string | null
          session_id?: string | null
          status?: string
          user_id: string
        }
        Update: {
          brain_id?: string
          created_at?: string | null
          db_name?: string
          db_path?: string
          id?: string
          img_path?: string
          robot_type?: string | null
          session_id?: string | null
          status?: string
          user_id?: string
        }
        Relationships: []
      }
      missions: {
        Row: {
          created_at: string | null
          description: string | null
          id: string
          is_active: boolean | null
          map_name: string | null
          name: string
          robot_id: string | null
          updated_at: string | null
          user_id: string
        }
        Insert: {
          created_at?: string | null
          description?: string | null
          id?: string
          is_active?: boolean | null
          map_name?: string | null
          name: string
          robot_id?: string | null
          updated_at?: string | null
          user_id: string
        }
        Update: {
          created_at?: string | null
          description?: string | null
          id?: string
          is_active?: boolean | null
          map_name?: string | null
          name?: string
          robot_id?: string | null
          updated_at?: string | null
          user_id?: string
        }
        Relationships: [
          {
            foreignKeyName: "missions_robot_id_fkey"
            columns: ["robot_id"]
            isOneToOne: false
            referencedRelation: "robots"
            referencedColumns: ["id"]
          },
        ]
      }
      paths: {
        Row: {
          created_at: string | null
          id: string
          map_name: string
          name: string
          points: Json
          updated_at: string | null
          user_id: string
        }
        Insert: {
          created_at?: string | null
          id?: string
          map_name: string
          name: string
          points: Json
          updated_at?: string | null
          user_id: string
        }
        Update: {
          created_at?: string | null
          id?: string
          map_name?: string
          name?: string
          points?: Json
          updated_at?: string | null
          user_id?: string
        }
        Relationships: []
      }
      places: {
        Row: {
          created_at: string | null
          id: string
          map_name: string
          name: string
          theta: number
          updated_at: string | null
          user_id: string
          x: number
          y: number
        }
        Insert: {
          created_at?: string | null
          id?: string
          map_name: string
          name: string
          theta: number
          updated_at?: string | null
          user_id: string
          x: number
          y: number
        }
        Update: {
          created_at?: string | null
          id?: string
          map_name?: string
          name?: string
          theta?: number
          updated_at?: string | null
          user_id?: string
          x?: number
          y?: number
        }
        Relationships: []
      }
      pointcloud_data: {
        Row: {
          created_at: string
          id: number
          map_link: string
          map_name: string
          updated_at: string | null
          user_id: string
        }
        Insert: {
          created_at?: string
          id?: number
          map_link: string
          map_name: string
          updated_at?: string | null
          user_id?: string
        }
        Update: {
          created_at?: string
          id?: number
          map_link?: string
          map_name?: string
          updated_at?: string | null
          user_id?: string
        }
        Relationships: []
      }
      robot_adoption_attempts: {
        Row: {
          created_at: string
          id: string
          serial_number: string
          success: boolean
          user_id: string
        }
        Insert: {
          created_at?: string
          id?: string
          serial_number: string
          success: boolean
          user_id: string
        }
        Update: {
          created_at?: string
          id?: string
          serial_number?: string
          success?: boolean
          user_id?: string
        }
        Relationships: []
      }
      robot_api_keys: {
        Row: {
          created_at: string | null
          id: string
          key_hash: string
          key_prefix: string
          last_used_at: string | null
          revoked_at: string | null
          robot_id: string
          user_id: string
        }
        Insert: {
          created_at?: string | null
          id?: string
          key_hash: string
          key_prefix: string
          last_used_at?: string | null
          revoked_at?: string | null
          robot_id: string
          user_id: string
        }
        Update: {
          created_at?: string | null
          id?: string
          key_hash?: string
          key_prefix?: string
          last_used_at?: string | null
          revoked_at?: string | null
          robot_id?: string
          user_id?: string
        }
        Relationships: [
          {
            foreignKeyName: "robot_api_keys_robot_id_fkey"
            columns: ["robot_id"]
            isOneToOne: false
            referencedRelation: "robots"
            referencedColumns: ["id"]
          },
        ]
      }
      robots: {
        Row: {
          address: string
          created_at: string | null
          id: string
          is_favorite: boolean | null
          key: string | null
          managed: boolean
          model_slug: string | null
          name: string
          provision_status: string | null
          serial_number: string | null
          type: string
          updated_at: string | null
          user_id: string
        }
        Insert: {
          address: string
          created_at?: string | null
          id?: string
          is_favorite?: boolean | null
          key?: string | null
          managed?: boolean
          model_slug?: string | null
          name: string
          provision_status?: string | null
          serial_number?: string | null
          type?: string
          updated_at?: string | null
          user_id: string
        }
        Update: {
          address?: string
          created_at?: string | null
          id?: string
          is_favorite?: boolean | null
          key?: string | null
          managed?: boolean
          model_slug?: string | null
          name?: string
          provision_status?: string | null
          serial_number?: string | null
          type?: string
          updated_at?: string | null
          user_id?: string
        }
        Relationships: []
      }
      ros_bags_data: {
        Row: {
          bag_link: string | null
          created_at: string
          id: number
          uploaded: boolean
          user_id: string
        }
        Insert: {
          bag_link?: string | null
          created_at?: string
          id?: number
          uploaded: boolean
          user_id: string
        }
        Update: {
          bag_link?: string | null
          created_at?: string
          id?: number
          uploaded?: boolean
          user_id?: string
        }
        Relationships: []
      }
      sound_clips: {
        Row: {
          created_at: string | null
          duration: number | null
          emoji: string | null
          file_path: string
          file_size: number | null
          id: string
          mime_type: string | null
          name: string
          updated_at: string | null
          user_id: string
        }
        Insert: {
          created_at?: string | null
          duration?: number | null
          emoji?: string | null
          file_path: string
          file_size?: number | null
          id?: string
          mime_type?: string | null
          name: string
          updated_at?: string | null
          user_id: string
        }
        Update: {
          created_at?: string | null
          duration?: number | null
          emoji?: string | null
          file_path?: string
          file_size?: number | null
          id?: string
          mime_type?: string | null
          name?: string
          updated_at?: string | null
          user_id?: string
        }
        Relationships: []
      }
      spatial_memories: {
        Row: {
          created_at: string
          description: string
          embedding: unknown
          id: string
          image_path: string
          metadata: Json
          objects: Json
          pose_theta: number | null
          pose_x: number | null
          pose_y: number | null
          robot_id: string
          session_id: string
          tags: string[]
          user_id: string
          zone_label: string | null
        }
        Insert: {
          created_at?: string
          description?: string
          embedding?: unknown
          id?: string
          image_path: string
          metadata?: Json
          objects?: Json
          pose_theta?: number | null
          pose_x?: number | null
          pose_y?: number | null
          robot_id: string
          session_id?: string
          tags?: string[]
          user_id: string
          zone_label?: string | null
        }
        Update: {
          created_at?: string
          description?: string
          embedding?: unknown
          id?: string
          image_path?: string
          metadata?: Json
          objects?: Json
          pose_theta?: number | null
          pose_x?: number | null
          pose_y?: number | null
          robot_id?: string
          session_id?: string
          tags?: string[]
          user_id?: string
          zone_label?: string | null
        }
        Relationships: []
      }
      tts_presets: {
        Row: {
          created_at: string | null
          display_order: number | null
          emoji: string | null
          id: string
          label: string
          text: string
          updated_at: string | null
          user_id: string
        }
        Insert: {
          created_at?: string | null
          display_order?: number | null
          emoji?: string | null
          id?: string
          label: string
          text: string
          updated_at?: string | null
          user_id: string
        }
        Update: {
          created_at?: string | null
          display_order?: number | null
          emoji?: string | null
          id?: string
          label?: string
          text?: string
          updated_at?: string | null
          user_id?: string
        }
        Relationships: []
      }
      user_invitations: {
        Row: {
          accepted_at: string | null
          created_at: string
          email: string
          expires_at: string
          id: string
          invited_by: string
          role: Database["public"]["Enums"]["app_role"]
          token: string
        }
        Insert: {
          accepted_at?: string | null
          created_at?: string
          email: string
          expires_at: string
          id?: string
          invited_by: string
          role?: Database["public"]["Enums"]["app_role"]
          token: string
        }
        Update: {
          accepted_at?: string | null
          created_at?: string
          email?: string
          expires_at?: string
          id?: string
          invited_by?: string
          role?: Database["public"]["Enums"]["app_role"]
          token?: string
        }
        Relationships: []
      }
      user_profiles: {
        Row: {
          agent_instructions: string | null
          audit_logging_enabled: boolean | null
          avatar_url: string | null
          connection_timeout: number | null
          created_at: string
          hide_branding: boolean | null
          id: string
          name: string | null
          nav_preferences: Json | null
          speed_mode: string | null
          theme_color: string | null
          updated_at: string
          user_id: string
        }
        Insert: {
          agent_instructions?: string | null
          audit_logging_enabled?: boolean | null
          avatar_url?: string | null
          connection_timeout?: number | null
          created_at?: string
          hide_branding?: boolean | null
          id?: string
          name?: string | null
          nav_preferences?: Json | null
          speed_mode?: string | null
          theme_color?: string | null
          updated_at?: string
          user_id: string
        }
        Update: {
          agent_instructions?: string | null
          audit_logging_enabled?: boolean | null
          avatar_url?: string | null
          connection_timeout?: number | null
          created_at?: string
          hide_branding?: boolean | null
          id?: string
          name?: string | null
          nav_preferences?: Json | null
          speed_mode?: string | null
          theme_color?: string | null
          updated_at?: string
          user_id?: string
        }
        Relationships: []
      }
      user_roles: {
        Row: {
          assigned_by: string | null
          can_control: boolean
          created_at: string
          id: string
          role: Database["public"]["Enums"]["app_role"]
          updated_at: string
          user_id: string
        }
        Insert: {
          assigned_by?: string | null
          can_control?: boolean
          created_at?: string
          id?: string
          role?: Database["public"]["Enums"]["app_role"]
          updated_at?: string
          user_id: string
        }
        Update: {
          assigned_by?: string | null
          can_control?: boolean
          created_at?: string
          id?: string
          role?: Database["public"]["Enums"]["app_role"]
          updated_at?: string
          user_id?: string
        }
        Relationships: []
      }
      video_recordings: {
        Row: {
          created_at: string | null
          duration_sec: number | null
          file_size_bytes: number | null
          frame_count: number | null
          id: number
          session_id: string | null
          user_id: string | null
          video_link: string | null
        }
        Insert: {
          created_at?: string | null
          duration_sec?: number | null
          file_size_bytes?: number | null
          frame_count?: number | null
          id?: number
          session_id?: string | null
          user_id?: string | null
          video_link?: string | null
        }
        Update: {
          created_at?: string | null
          duration_sec?: number | null
          file_size_bytes?: number | null
          frame_count?: number | null
          id?: number
          session_id?: string | null
          user_id?: string | null
          video_link?: string | null
        }
        Relationships: []
      }
      waypoints: {
        Row: {
          created_at: string | null
          id: string
          is_reached: boolean | null
          mission_id: string
          order_index: number
          reached_at: string | null
          theta: number
          updated_at: string | null
          x: number
          y: number
        }
        Insert: {
          created_at?: string | null
          id?: string
          is_reached?: boolean | null
          mission_id: string
          order_index: number
          reached_at?: string | null
          theta: number
          updated_at?: string | null
          x: number
          y: number
        }
        Update: {
          created_at?: string | null
          id?: string
          is_reached?: boolean | null
          mission_id?: string
          order_index?: number
          reached_at?: string | null
          theta?: number
          updated_at?: string | null
          x?: number
          y?: number
        }
        Relationships: [
          {
            foreignKeyName: "waypoints_mission_id_fkey"
            columns: ["mission_id"]
            isOneToOne: false
            referencedRelation: "missions"
            referencedColumns: ["id"]
          },
        ]
      }
      yolo_data: {
        Row: {
          confidence_score: number
          created_at: string
          HD_image_link: string | null
          id: number
          image_link: string | null
          object_id: number
          object_identified: string
          session_id: string
          track_id: number | null
          user_id: string
        }
        Insert: {
          confidence_score: number
          created_at?: string
          HD_image_link?: string | null
          id?: never
          image_link?: string | null
          object_id: number
          object_identified: string
          session_id?: string
          track_id?: number | null
          user_id: string
        }
        Update: {
          confidence_score?: number
          created_at?: string
          HD_image_link?: string | null
          id?: never
          image_link?: string | null
          object_id?: number
          object_identified?: string
          session_id?: string
          track_id?: number | null
          user_id?: string
        }
        Relationships: []
      }
    }
    Views: {
      [_ in never]: never
    }
    Functions: {
      admin_revoke_user_sessions: {
        Args: { p_target_user_id: string }
        Returns: undefined
      }
      custom_access_token_hook: { Args: { event: Json }; Returns: Json }
      get_user_role: {
        Args: never
        Returns: Database["public"]["Enums"]["app_role"]
      }
      get_users_with_roles: {
        Args: never
        Returns: {
          avatar_url: string
          created_at: string
          email: string
          id: string
          last_sign_in_at: string
          name: string
          role: Database["public"]["Enums"]["app_role"]
        }[]
      }
      has_role: {
        Args: { required_role: Database["public"]["Enums"]["app_role"] }
        Returns: boolean
      }
      match_spatial_memories: {
        Args: {
          match_count?: number
          match_threshold?: number
          near_radius?: number
          near_x?: number
          near_y?: number
          p_user_id?: string
          query_embedding: unknown
        }
        Returns: {
          created_at: string
          description: string
          distance_m: number
          id: string
          image_path: string
          objects: Json
          pose_theta: number
          pose_x: number
          pose_y: number
          similarity: number
          tags: string[]
          zone_label: string
        }[]
      }
      spatial_memory_heatmap: {
        Args: {
          min_similarity?: number
          p_user_id?: string
          query_embedding: unknown
        }
        Returns: {
          description: string
          pose_x: number
          pose_y: number
          similarity: number
          zone_label: string
        }[]
      }
    }
    Enums: {
      app_role: "super_admin" | "admin" | "operator"
    }
    CompositeTypes: {
      [_ in never]: never
    }
  }
}

type DatabaseWithoutInternals = Omit<Database, "__InternalSupabase">

type DefaultSchema = DatabaseWithoutInternals[Extract<keyof Database, "public">]

export type Tables<
  DefaultSchemaTableNameOrOptions extends
    | keyof (DefaultSchema["Tables"] & DefaultSchema["Views"])
    | { schema: keyof DatabaseWithoutInternals },
  TableName extends DefaultSchemaTableNameOrOptions extends {
    schema: keyof DatabaseWithoutInternals
  }
    ? keyof (DatabaseWithoutInternals[DefaultSchemaTableNameOrOptions["schema"]]["Tables"] &
        DatabaseWithoutInternals[DefaultSchemaTableNameOrOptions["schema"]]["Views"])
    : never = never,
> = DefaultSchemaTableNameOrOptions extends {
  schema: keyof DatabaseWithoutInternals
}
  ? (DatabaseWithoutInternals[DefaultSchemaTableNameOrOptions["schema"]]["Tables"] &
      DatabaseWithoutInternals[DefaultSchemaTableNameOrOptions["schema"]]["Views"])[TableName] extends {
      Row: infer R
    }
    ? R
    : never
  : DefaultSchemaTableNameOrOptions extends keyof (DefaultSchema["Tables"] &
        DefaultSchema["Views"])
    ? (DefaultSchema["Tables"] &
        DefaultSchema["Views"])[DefaultSchemaTableNameOrOptions] extends {
        Row: infer R
      }
      ? R
      : never
    : never

export type TablesInsert<
  DefaultSchemaTableNameOrOptions extends
    | keyof DefaultSchema["Tables"]
    | { schema: keyof DatabaseWithoutInternals },
  TableName extends DefaultSchemaTableNameOrOptions extends {
    schema: keyof DatabaseWithoutInternals
  }
    ? keyof DatabaseWithoutInternals[DefaultSchemaTableNameOrOptions["schema"]]["Tables"]
    : never = never,
> = DefaultSchemaTableNameOrOptions extends {
  schema: keyof DatabaseWithoutInternals
}
  ? DatabaseWithoutInternals[DefaultSchemaTableNameOrOptions["schema"]]["Tables"][TableName] extends {
      Insert: infer I
    }
    ? I
    : never
  : DefaultSchemaTableNameOrOptions extends keyof DefaultSchema["Tables"]
    ? DefaultSchema["Tables"][DefaultSchemaTableNameOrOptions] extends {
        Insert: infer I
      }
      ? I
      : never
    : never

export type TablesUpdate<
  DefaultSchemaTableNameOrOptions extends
    | keyof DefaultSchema["Tables"]
    | { schema: keyof DatabaseWithoutInternals },
  TableName extends DefaultSchemaTableNameOrOptions extends {
    schema: keyof DatabaseWithoutInternals
  }
    ? keyof DatabaseWithoutInternals[DefaultSchemaTableNameOrOptions["schema"]]["Tables"]
    : never = never,
> = DefaultSchemaTableNameOrOptions extends {
  schema: keyof DatabaseWithoutInternals
}
  ? DatabaseWithoutInternals[DefaultSchemaTableNameOrOptions["schema"]]["Tables"][TableName] extends {
      Update: infer U
    }
    ? U
    : never
  : DefaultSchemaTableNameOrOptions extends keyof DefaultSchema["Tables"]
    ? DefaultSchema["Tables"][DefaultSchemaTableNameOrOptions] extends {
        Update: infer U
      }
      ? U
      : never
    : never

export type Enums<
  DefaultSchemaEnumNameOrOptions extends
    | keyof DefaultSchema["Enums"]
    | { schema: keyof DatabaseWithoutInternals },
  EnumName extends DefaultSchemaEnumNameOrOptions extends {
    schema: keyof DatabaseWithoutInternals
  }
    ? keyof DatabaseWithoutInternals[DefaultSchemaEnumNameOrOptions["schema"]]["Enums"]
    : never = never,
> = DefaultSchemaEnumNameOrOptions extends {
  schema: keyof DatabaseWithoutInternals
}
  ? DatabaseWithoutInternals[DefaultSchemaEnumNameOrOptions["schema"]]["Enums"][EnumName]
  : DefaultSchemaEnumNameOrOptions extends keyof DefaultSchema["Enums"]
    ? DefaultSchema["Enums"][DefaultSchemaEnumNameOrOptions]
    : never

export type CompositeTypes<
  PublicCompositeTypeNameOrOptions extends
    | keyof DefaultSchema["CompositeTypes"]
    | { schema: keyof DatabaseWithoutInternals },
  CompositeTypeName extends PublicCompositeTypeNameOrOptions extends {
    schema: keyof DatabaseWithoutInternals
  }
    ? keyof DatabaseWithoutInternals[PublicCompositeTypeNameOrOptions["schema"]]["CompositeTypes"]
    : never = never,
> = PublicCompositeTypeNameOrOptions extends {
  schema: keyof DatabaseWithoutInternals
}
  ? DatabaseWithoutInternals[PublicCompositeTypeNameOrOptions["schema"]]["CompositeTypes"][CompositeTypeName]
  : PublicCompositeTypeNameOrOptions extends keyof DefaultSchema["CompositeTypes"]
    ? DefaultSchema["CompositeTypes"][PublicCompositeTypeNameOrOptions]
    : never

export const Constants = {
  graphql_public: {
    Enums: {},
  },
  public: {
    Enums: {
      app_role: ["super_admin", "admin", "operator"],
    },
  },
} as const
