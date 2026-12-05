import time

import pytest

from dvrk_force_tools.forcen import ForceNDriver, Framer, parse_sample


def test_samples_keep_the_serial_read_times(monkeypatch):
    driver = ForceNDriver('unused')
    start = time.monotonic_ns()
    times = iter([start, start + 10_000_000])
    monkeypatch.setattr('dvrk_force_tools.serial_reader.time.monotonic_ns', lambda: next(times))

    def read_samples():
        yield (1., 2., 3.)
        yield (4., 5., 6.)
        driver.stop_event.set()

    driver.stream(read_samples)
    assert driver.take_samples(timed=True) == [
        ((1., 2., 3.), start), ((4., 5., 6.), start + 10_000_000),
    ]
    assert driver.take_samples() == []


def test_fragmentation():
    f = Framer()
    assert f.feed(b'<1000 -20') == []
    assert parse_sample(f.feed(b'00 3000>')[0]) == [1000, -2000, 3000]


def test_tare_waits_for_completion():
    d = ForceNDriver('unused')
    class Serial:
        def write(self, data):
            sent.append(data)
    sent = []
    d.serial = Serial()
    responses = iter([[b'e0x1'], [b'e0x1'], [b'e0x4'], [b'e0x1']])
    d.receive = lambda: next(responses)
    d.state_to('Streaming')
    assert d.request_tare()
    assert not d.request_tare()
    assert d.take_samples() == []
    d.tare()
    assert sent == [b'<SDM0>', b'<SDM3>', b'<SDM2>']
    assert d.snapshot()['state'] == 'Streaming'


def test_tare_failure_does_not_restart():
    d = ForceNDriver('unused')
    sent = []
    class Serial:
        def write(self, data):
            sent.append(data)
    d.serial = Serial()
    responses = iter([[b'e0x1'], [b'e0x99']])
    d.receive = lambda: next(responses)
    with pytest.raises(RuntimeError):
        d.tare()
    assert b'<SDM2>' not in sent
    assert d.take_samples() == []
