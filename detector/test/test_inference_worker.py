"""Check the bounded inference handoff without loading model weights."""

from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import Mock

from detector.person_detector import PersonDetector


def test_busy_worker_keeps_only_latest_frame():
    """Keep the original newest message while the previous inference runs."""
    job = Future()
    state = SimpleNamespace(
        pending=job, latest=None, received=0, overwritten=0, last_start=0,
        worker=Mock(), _infer=Mock(), _complete=Mock(),
        get_parameter=lambda name: SimpleNamespace(value={
            'max_inference_hz': 5., 'confidence_threshold': .5, 'input_size': 640,
        }[name]))
    PersonDetector._on_image(state, 'old')
    PersonDetector._process_latest(state)
    state.worker.submit.assert_not_called()
    PersonDetector._on_image(state, 'new')
    job.set_result('completed old job')
    PersonDetector._process_latest(state)
    assert state.worker.submit.call_args.args[1][0] == 'new'
    assert state.latest is None
    assert state.received == 2
    assert state.overwritten == 1
