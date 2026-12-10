<p align="center">
  <a href="https://botbot.bot" target="_blank">
    <img src="../docs/images/brand/botbrain_logo.png" alt="BotBot" width="250">
  </a>
</p>

<h1 align="center"><img src="../docs/images/features/database.png" alt="" width="48" align="absmiddle"> Self-hosted Supabase for BotBrain</h1>

<p align="center"><b>Database, File Storage and Robot API for the Web Dashboard</b></p>

<p align="center">
  <img src="https://img.shields.io/badge/Supabase-self--hosted-3ECF8E?logo=supabase&logoColor=white" alt="Supabase self-hosted">
  <img src="https://img.shields.io/badge/PostgreSQL-17-4169E1?logo=postgresql&logoColor=white" alt="PostgreSQL 17">
  <img src="https://img.shields.io/badge/Docker-Compose-2496ED?logo=docker&logoColor=white" alt="Docker Compose">
  <img src="https://img.shields.io/badge/Software-AGPL--3.0-blue" alt="AGPL-3.0">
</p>

A minimal, self-contained [Supabase](https://supabase.com/docs/guides/self-hosting)
stack providing everything the BotBrain web dashboard needs — and nothing more:

| Service   | Container           | Purpose                                        |
|-----------|---------------------|------------------------------------------------|
| `db`      | `botbrain-db`       | Postgres 17 — BotBrain's tables                |
| `auth`    | `botbrain-auth`     | GoTrue — owns the `auth` schema the migrations reference; nobody signs in (see [Security model](#security-model-one-local-user-no-rls)) |
| `rest`    | `botbrain-rest`     | PostgREST — the data API                       |
| `realtime`| `realtime-dev.supabase-realtime` | Live updates — new detections, missions, waypoints, paths and places reach open pages without a reload |
| `storage` | `botbrain-storage`  | File storage — private `profile-pictures` and `yolo_images` buckets |
| `kong`    | `botbrain-kong`     | API gateway — the single `SUPABASE_URL` entry  |
| `studio`  | `botbrain-studio`   | Admin dashboard — browse tables and data       |
| `meta`    | `botbrain-meta`     | Postgres metadata API (backs Studio)           |
| `functions`| `botbrain-functions`| Edge runtime — hosts `robot-api`, the endpoint bot_yolo uploads through |

Dropped from the full self-hosted stack: imgproxy, Supavisor, analytics/logs.
BotBrain does not use them.

## Security model: one local user, no RLS

The dashboard has no login. It runs as one fixed synthetic user,
`00000000-0000-4000-8000-000000000001` (`LOCAL_USER_ID` in
`frontend/src/utils/local-user.ts`), which is not a row in `auth.users` and never
holds a session. `migrations/005_oss_single_user.sql` adapts the schema to that:

- drops every foreign key from the public tables to `auth.users`;
- drops their RLS policies and disables RLS on every public table;
- lets the `anon` role use the two app buckets, `profile-pictures` and
  `yolo_images` — RLS on `storage.objects` cannot be turned off, so this is done
  with a policy, and objects in any other bucket stay unreachable;
- seeds the local user's profile.

The consequence: **the anon key is effectively the database password.** It is
baked into the dashboard bundle, and with RLS off it grants full read/write on
every BotBrain table to anyone who can reach Kong. That is the intended trade for
a robot on its own network. Never expose Kong (`KONG_HTTP_PORT`) or Postgres
(`POSTGRES_PORT`) to the internet — if you need that, restore accounts and an RLS
schema first.

An install that predates migration 005 may still have rows in `auth.users`; they
are inert.

## Prerequisites

- Docker Engine with the `docker compose` plugin ([install](https://docs.docker.com/engine/install/))
- `openssl` (present by default on virtually every Linux distro)

## Setup

```bash
sh setup.sh        # interactive: prompts for URLs
sh setup.sh -y     # non-interactive: localhost defaults
```

The script creates `.env` with freshly generated secrets and pulls the
Docker images — it does **not** start any containers. It prints the anon key the
dashboard needs. On a robot install `utils/install.sh` already puts it in the
**repository root** `.env` (the file `docker-compose.yaml` feeds to the web
server), and `sh run.sh root-env` prints what that file should contain. That
output is a report: never redirect it into `.env` — the shell truncates the file
first, losing `PORT` and the robot key. For `npm run dev` outside Docker, put the
values in `frontend/.env.local` instead:

```bash
NEXT_PUBLIC_SUPABASE_URL=http://localhost:8000
NEXT_PUBLIC_SUPABASE_ANON_KEY=<generated>
```

Re-running `setup.sh` is safe: it keeps the existing `.env`.

## Running the stack

> ❗ **Important**
>
> **On an installed robot, systemd owns this stack.** `utils/install.sh` enables
> `supabase.service`, so the normal controls are:
>
> ```bash
> sudo systemctl start|stop|restart supabase.service
> ```
>
> The unit runs plain `docker compose up -d --wait`, then `utils/link_robot.sh`
> (see [Robot detection uploads](#robot-detection-uploads-bot_yolo)). Two things
> follow from that:
>
> - **It does not apply migrations.** After a `git pull` that adds a file to
>   `migrations/`, run `sh run.sh migrate` once — a reboot will not do it.
> - **It is what brings the stack up at boot.** Its `ExecStop` stops the
>   containers explicitly, so Docker's `restart: unless-stopped` does not revive
>   them after a reboot. If the unit is disabled, Supabase stays down —
>   `systemctl is-enabled supabase.service` should print `enabled`.
>
> The unit is `Type=oneshot` with `RemainAfterExit=yes`, so if you stop the
> containers by hand (`docker compose down`) systemd still believes the service
> is active and a later `systemctl start` does nothing — use `systemctl restart`
> to bring things back in sync. The commands below are for standalone use and
> for debugging.

Once `setup.sh` has created `.env`, start the stack with either the helper
script or plain docker compose.

### Option A — the helper script

```bash
sh run.sh start      # start the stack + apply BotBrain's database schema
sh run.sh stop       # stop the stack (docker compose down)
sh run.sh restart    # restart the stack (or: sh run.sh restart kong)
sh run.sh status     # show container health
sh run.sh logs       # follow logs (or: sh run.sh logs auth)
sh run.sh migrate    # apply pending migrations (idempotent)
sh run.sh secrets    # print passwords and API keys
sh run.sh root-env   # print what the repository-root .env should contain
```

`sh run.sh start` does everything — starts the containers and applies
BotBrain's database schema — so it's safe to use every time.

### Option B — plain docker compose

`docker compose up -d` starts the containers but does **not** create
BotBrain's database schema (tables, policies, buckets) — that's SQL, not a
container. So the **first time** on a fresh database, run the migration step
once:

```bash
docker compose up -d
sh run.sh migrate    # first time only — idempotent, skips anything applied
```

**Every time after that**, plain docker compose is all you need — the
schema persists in `volumes/db/data/`:

```bash
docker compose up -d     # start
docker compose down      # stop
```

You'd only need `sh run.sh migrate` again if you add new files to
`migrations/` or wipe the database (see [Resetting](#resetting)).

Postgres is reachable directly for maintenance:

```bash
psql "postgres://postgres:<POSTGRES_PASSWORD>@localhost:5432/postgres"
```

## Browsing tables and data (Studio)

Open Kong's port in a browser — `http://localhost:8000` on this machine,
`http://<robot-ip>:8000` from another one — and log in with
`DASHBOARD_USERNAME` / `DASHBOARD_PASSWORD` (`sh run.sh secrets` prints
them). The **Table Editor** shows all BotBrain tables and rows, and the
**SQL Editor** runs ad-hoc queries.

If you want to trim the stack to the bare API footprint, Studio and its
helper are the two services BotBrain itself never talks to — stop them
with `docker compose rm -sf studio meta`.

## Resetting

To wipe everything and start from a clean slate (new secrets, empty
database):

```bash
docker compose down
sudo rm -rf volumes/db/data volumes/storage   # delete all data (owned by the containers' users)
rm .env                                        # force new secrets
sh setup.sh                                    # regenerate .env + pull images
sh run.sh start                                # start + re-apply the schema
```

`setup.sh` writes the defaults. If the install chose custom values
(`KONG_HTTP_PORT`, `SITE_URL`, …), set them again in `.env` before
`sh run.sh start`.

After a reset the API keys change. Compare `sh run.sh root-env` with the
repository-root `.env`, update `NEXT_PUBLIC_SUPABASE_ANON_KEY` there by hand,
and rebuild the frontend, since the key is baked into the build:

```bash
cd .. && docker compose up web_server_builder && docker compose up -d --force-recreate web_server_prod
```

The Studio dashboard password changes too. The robot's own key needs nothing:
the next boot reissues it (see below).

## Accessing from other devices

The dashboard needs no per-device setup. `NEXT_PUBLIC_SUPABASE_URL` is written
as `http://localhost:<kong port>`, and in the browser
`frontend/src/utils/supabase-url.ts` swaps `localhost` for whatever host is in the
address bar, keeping only the port. So the dashboard reaches Supabase from any
device on the network — by IP, hostname or mDNS — and keeps working when the
robot changes networks, with no address written into any config file. Kong
listens on all interfaces for exactly this.

`SUPABASE_PUBLIC_URL`, `API_EXTERNAL_URL` and `SITE_URL` in `.env` are read only
by GoTrue, Storage and Studio, for URLs they generate themselves. The dashboard
never reads them, and with no sign-in there are no auth e-mails or redirects for
them to get wrong.

## Robot detection uploads (bot_yolo)

`bot_yolo` can push detections here — a row into `yolo_data` and the annotated
frame into the `yolo_images` bucket — when enabled at runtime. Both are created
by `migrations/003_yolo_detections.sql`, so `sh run.sh migrate` is all the
database side needs.

Uploads go through the `robot-api` Edge Function (`volumes/functions/robot-api`),
served by the `functions` service. The robot presents one credential and the
function resolves the rest, so it needs no `service_role` key and no user id:

```bash
SUPABASE_KEY=rb_<32 hex>                    # robot API key
SUPABASE_URL=http://localhost:8000          # optional; this is the default
```

Only the SHA-256 of the key is stored, in `robot_api_keys` (see
`migrations/004_robot_api_keys.sql`), so a database dump hands out no working
credentials, and revoking is one `UPDATE`. It is the same contract the hosted
edition uses, which keeps the robot-side client shared between editions.

You do not write those by hand. `utils/link_robot.sh` issues a key for the
dashboard's local user and writes it into a marked block in the
repository-root `.env`, leaving the rest of the file alone (`SUPABASE_URL` is
added only when Kong is not on the default port). It runs on every boot from this
backend's own unit (`ExecStartPost` in `utils/systemd/supabase.service` — the point where
`up -d --wait` has already made the database healthy), so there is nothing to do
in the dashboard: the robot links itself on the first boot after installation.
During the install itself the unit starts before the schema exists, so that
first attempt just logs and exits.

The key belongs to a `robots` row, which is also what the dashboard's Fleet page
lists. The script creates it when no robot with that name exists: the name is
`robot_model` from `robot_config.yaml`, the `type` is the matching dashboard
profile (`go2w` → `Go2W-R1`), and the address is `localhost`, which the dashboard
replaces with the host in the browser's address bar. A row created by an older
version of the script stored the model itself as the `type`, which makes the
dashboard warn that the profile was not found. Delete that robot on the Fleet page
and reboot, and the next boot creates it again correctly.

To link right away:

```bash
sudo ../utils/link_robot.sh
```

While the key in `.env` is valid, the script changes nothing. When it is missing
or revoked, the script issues a new one, revokes any other live key for the robot,
and recreates the `yolo` container to pick it up — which also makes it
self-healing: after a database reset, the next boot re-links. To rotate the key,
revoke the current one and run the script again:

```bash
docker compose exec -T db psql -U supabase_admin -d postgres -c \
  "update robot_api_keys set revoked_at = now() where revoked_at is null;"
sudo ../utils/link_robot.sh
```

To see the robot's keys and their audit trail:

```bash
docker compose exec -T db psql -U supabase_admin -d postgres -c \
  "select r.name as robot, k.key_prefix, k.created_at, k.last_used_at, k.revoked_at
     from robot_api_keys k
     join robots r on r.id = k.robot_id
    order by k.created_at desc;"
```

The robot never holds the anon key or the `service_role` key. The Edge Function
is the only component with `service_role`, it stays inside the compose network,
and it stamps `user_id` and the storage prefix itself, ignoring any the robot
sends; its writes are limited to a table whitelist. Kong's `/functions/v1` route
carries no `key-auth` plugin, so the robot key is the only thing guarding that
endpoint — but with RLS off the anon key already opens every table (see
[Security model](#security-model-one-local-user-no-rls)), so the rule is the same
for both: keep Kong on the robot's own network. Leaving `SUPABASE_KEY` unset
simply disables uploads; detection itself keeps working.

## Notes

- **Sign-up settings are inert.** `.env` keeps the upstream GoTrue settings
  (`ENABLE_EMAIL_*`, `SMTP_*`, `DISABLE_SIGNUP`), but this edition has no
  sign-in, so nothing depends on them.
- **Ports**: Kong uses `8000`/`8443`, Postgres uses `5432`. These collide
  with a full self-hosted Supabase stack — don't run both at once (or
  change `KONG_HTTP_PORT`/`POSTGRES_PORT` in `.env`).
- New `.sql` files added to `migrations/` are applied by `sh run.sh migrate`
  (or `sh run.sh start`) — in filename order, each exactly once, tracked in
  `_botbrain.migrations`. `supabase.service` never runs them.
- `.env`, `volumes/db/data/` (database), and `volumes/storage/` (uploaded
  files) hold your deployment's state and are gitignored. Back them up if
  the data matters.

---

<p align="center">Made with 💜 in Brazil</p>

<p align="right">
  <img src="../docs/images/brand/icon.png" width="110">
</p>
