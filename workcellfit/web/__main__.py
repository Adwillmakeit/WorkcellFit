"""Entry point: ``python -m workcellfit.web``.

Host and port default to the ``WORKCELLFIT_HOST``/``HOST`` and ``PORT``
environment variables, then to ``127.0.0.1:8000``. This lets a hosting service
inject its own port without a code change.
"""

from __future__ import annotations

import argparse

from workcellfit.web.server import serve


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="python -m workcellfit.web",
        description="Run the WorkcellFit web UI and JSON API.",
    )
    parser.add_argument("--host", default=None, help="bind address (default: env HOST or 127.0.0.1)")
    parser.add_argument("--port", type=int, default=None, help="port (default: env PORT or 8000)")
    parser.add_argument(
        "--open", action="store_true", help="open the page in the default browser"
    )
    args = parser.parse_args(argv)
    serve(args.host, args.port, open_browser=args.open)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
