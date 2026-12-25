"""Entry point for running RUA standalone or as a managed subprocess."""

import argparse
import os

import uvicorn

from . import HOST, PORT
from .app import create_app


def main():
    parser = argparse.ArgumentParser(description='LimX TRON2 RUA web service')
    parser.add_argument('--host', default=os.environ.get('TRON2_RUA_HOST', HOST))
    parser.add_argument('--port', type=int, default=int(os.environ.get('TRON2_RUA_PORT', PORT)))
    args = parser.parse_args()
    uvicorn.run(
        create_app(),
        host=args.host,
        port=args.port,
        access_log=False,
        log_level='warning',
    )


if __name__ == '__main__':
    main()
