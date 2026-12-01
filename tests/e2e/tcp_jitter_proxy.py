#!/usr/bin/env python3
"""Bidirectional asyncio TCP proxy with independently sampled packet delays."""
from __future__ import annotations

import argparse
import asyncio
import random


async def pump(reader: asyncio.StreamReader, writer: asyncio.StreamWriter, low: float, high: float):
    try:
        while data := await reader.read(4096):
            await asyncio.sleep(random.uniform(low, high))
            writer.write(data)
            await writer.drain()
    except (ConnectionError, asyncio.CancelledError):
        pass
    finally:
        try:
            writer.close()
            await writer.wait_closed()
        except ConnectionError:
            pass


async def main(args):
    async def accept(client_reader, client_writer):
        try:
            server_reader, server_writer = await asyncio.open_connection(args.target_host, args.target_port)
        except OSError:
            client_writer.close()
            await client_writer.wait_closed()
            return
        tasks = [
            asyncio.create_task(pump(client_reader, server_writer, args.min_delay / 1000, args.max_delay / 1000)),
            asyncio.create_task(pump(server_reader, client_writer, args.min_delay / 1000, args.max_delay / 1000)),
        ]
        await asyncio.gather(*tasks)

    server = await asyncio.start_server(accept, args.listen_host, args.listen_port)
    async with server:
        await server.serve_forever()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--listen-host", default="127.0.0.1")
    parser.add_argument("--listen-port", type=int, default=5002)
    parser.add_argument("--target-host", default="127.0.0.1")
    parser.add_argument("--target-port", type=int, default=5000)
    parser.add_argument("--min-delay", type=int, default=50)
    parser.add_argument("--max-delay", type=int, default=200)
    asyncio.run(main(parser.parse_args()))
