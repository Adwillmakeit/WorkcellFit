"""Entry point: ``python -m workcellfit.web``."""

from __future__ import annotations

import argparse

from workcellfit.web.server import serve


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="python -m workcellfit.web",
        description="Run the WorkcellFit local web UI.",
    )
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument(
        "--open", action="store_true", help="open the page in the default browser"
    )
    args = parser.parse_args(argv)
    serve(args.host, args.port, open_browser=args.open)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
