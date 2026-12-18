# Deployment guide

WorkcellFit v1 runs as a small Python web service. The HTTP layer uses only the
standard library: one process serves the static page and the JSON API, and every
number comes from the existing engine in the same process.

**Deployment status:** configuration is prepared and checked locally. No public
hosting account was connected in this work, so the application is **not**
deployed yet and there is no public URL yet. Follow the steps below to publish
it.

## What the service needs

- Python 3.11 (tested on 3.11.9). `requirements.txt` pins the tested runtime
  versions of NumPy, SciPy and PyYAML.
- The whole repository checkout: `scenarios/`, `data/robots/ur10e/` and the
  package under `workcellfit/`. The start command runs from the repository
  root, or you can set `WORKCELLFIT_ROOT` to its path.
- No build step for the frontend. Static files are read from
  `workcellfit/web/static/`.
- No secret, API key or database.

## Start command

The server binds to `--host`/`--port`, or to `WORKCELLFIT_HOST`/`HOST` and
`PORT`. A hosting platform that injects `PORT` needs no code change:

```bash
python -m workcellfit.web --host 0.0.0.0 --port $PORT
```

Check the service:

```bash
curl http://127.0.0.1:8000/api/health
# {"status": "ok", "service": "workcellfit", "robot": "ur10e", "scenarios": 8, "demo_mode": false}
```

Windows PowerShell local production-style run:

```powershell
$env:PORT = "8000"
python -m workcellfit.web --host 127.0.0.1 --port $env:PORT
```

Windows Git Bash:

```bash
python -m workcellfit.web --host 127.0.0.1 --port 8000
```

## Environment variables

| Variable | Default | Purpose |
| --- | --- | --- |
| `PORT` | `8000` | Port to listen on when `--port` is not given. |
| `WORKCELLFIT_HOST` / `HOST` | `127.0.0.1` | Bind address when `--host` is not given. |
| `WORKCELLFIT_ROOT` | repository beside the package, else current folder | Folder with `scenarios/` and `data/`. |
| `WORKCELLFIT_SCENARIOS` | `<root>/scenarios` | Alternative folder of approved YAML scenarios. |
| `WORKCELLFIT_DEMO` | off | Marks demo mode in `/api/health`. |
| `WORKCELLFIT_DEMO_SCENARIOS` | all bundled | Comma-separated scenario ids shown in the selector. Unknown names are ignored; a filter with no matches falls back to all. |
| `WORKCELLFIT_MAX_TRIALS` | `100` | Maximum robustness trials in one request. |
| `WORKCELLFIT_MAX_CANDIDATES` | `400` | Maximum grid candidates in one scenario request. |
| `WORKCELLFIT_MAX_ROBUSTNESS_PLACEMENTS` | `5` | Maximum placements in one robustness request. |
| `WORKCELLFIT_MAX_DENSE_PLACEMENTS` | `3` | Maximum placements in one dense-check request. |
| `WORKCELLFIT_MAX_CONCURRENT_JOBS` | `2` | Heavy checks that may run at once. Extra requests get HTTP 429. |

The request body limit is fixed at 32 KiB. The browser can only ask for an
approved scenario id from the allowlist; it cannot send a file path, a YAML
file or a custom seam. All requests above a limit get a clear error. The server
does **not** reduce a requested trial count.

## Option A: Render (Blueprint)

`render.yaml` in the repository root describes a Render web service:

- Runtime: Python, `PYTHON_VERSION=3.11.9`, pinned by `requirements.txt`.
- Build: `pip install -r requirements.txt`.
- Start: `python -m workcellfit.web --host 0.0.0.0 --port $PORT`.
- Health check: `/api/health`.
- Demo limits: `WORKCELLFIT_DEMO=1`, `WORKCELLFIT_MAX_TRIALS=20`,
  `WORKCELLFIT_MAX_ROBUSTNESS_PLACEMENTS=1`, `WORKCELLFIT_MAX_DENSE_PLACEMENTS=2`,
  `WORKCELLFIT_MAX_CONCURRENT_JOBS=1`.
- Curated selector: `straight_seam`, `path_seam`, `welding_seam`,
  `welding_orientation_failure`, `collision_seam`, `robust_compare`.
  The heavy collision robustness demo is left out of the public list; a local
  run with `python -m workcellfit.web` shows all eight scenarios.

Steps:

1. Push the release branch and merge it into `master` on GitHub.
2. Sign in at <https://dashboard.render.com/>.
3. Choose **New → Blueprint**, connect the `Adwillmakeit/WorkcellFit` repository
   and apply the detected `render.yaml`.
4. Wait for the first deploy. Open `https://<service-name>.onrender.com/api/health`
   and confirm `"status": "ok"`.
5. Open the root URL and run the scenarios. Copy the public URL into the README
   only after you have checked it in a browser.

Manual alternative without the Blueprint: **New → Web Service**, connect the
repository, set the build command, start command, health check path and the
environment variables listed above.

Render's free plan sleeps after a period without traffic. The first request
after sleep can take several seconds while the robot description loads.

## Option B: any container host

A `Dockerfile` is included. It runs as a non-root user, reads `PORT` and sets
the same demo limits as `render.yaml`.

```bash
docker build -t workcellfit .
docker run --rm -p 8000:8000 workcellfit
```

Then open <http://127.0.0.1:8000/>. Docker was not available on the
development machine, so the image build is prepared but not tested there.

## Public-access safety

- Only the fixed static files and the JSON API endpoints are served.
- Scenario ids are checked against an allowlist built from the bundled folder.
- Request bodies are capped at 32 KiB; numeric inputs are validated.
- Grid size, trial count, placement count and concurrent heavy jobs are capped.
- Security headers are sent (`Content-Security-Policy`, `X-Content-Type-Options`,
  `X-Frame-Options`, `Referrer-Policy`).
- The page has no sign-in, upload, database, analytics or third-party script.
- Collision-enabled robustness is slow by design: 100 trials on the example
  took about 314 s on the development machine (`BENCHMARKS.md` section 6). The
  demo limit of 20 trials is stated in the page; the UI shows the configured
  count and the server limit before you run, and the server rejects a count over
  the limit instead of silently lowering it.

## Reproducibility

- `requirements.txt` pins the tested runtime versions.
- CI (`.github/workflows/ci.yml`) runs the checks on Ubuntu and Windows with
  Python 3.11.
- The engine has no runtime dependency outside NumPy, SciPy and PyYAML; the
  server and frontend add none.

## What is not done yet

- The application has not been deployed to a public host from this workspace.
- No custom domain, HTTPS certificate or uptime monitor is configured.
- The public demo is a screening aid, not a production planner; all limits in
  the README still apply.
