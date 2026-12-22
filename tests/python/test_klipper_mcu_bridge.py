import asyncio
import importlib.util
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def test_parser_failures_are_reported_and_tasks_are_held_until_done(capsys):
    path = ROOT / 'public/klipper/slideprinter/klipper_linux_mcu_bridge.py'
    spec = importlib.util.spec_from_file_location('klipper_linux_mcu_bridge', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    class Parser:
        def __init__(self):
            self.seen = []

        async def feed(self, data, timestamp):
            await asyncio.sleep(0)
            if data == b'bad':
                raise ValueError('bad packet')
            self.seen.append(data)

    async def run():
        parser = Parser()
        bridge = module.FDBridge(asyncio.get_running_loop(), -1, -1, parser_ab=parser)
        for data in (b'one', b'bad', b'two'):
            bridge._schedule_feed(parser, data)
        assert len(bridge._feed_tasks) == 3
        await asyncio.gather(*bridge._feed_tasks, return_exceptions=True)
        await asyncio.sleep(0)
        assert not bridge._feed_tasks
        assert parser.seen == [b'one', b'two']

    asyncio.run(run())
    assert "ValueError('bad packet')" in capsys.readouterr().err
