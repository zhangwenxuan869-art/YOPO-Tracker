"""Expired callback prefixes must finish or cancel the future candidate they recorded."""
from types import SimpleNamespace
import pytest
import experiments.d2.record as recording


@pytest.mark.parametrize('decision', ['activate', 'cancel', 'shutdown'])
def test_prefix_does_not_erase_an_unresolved_future_candidate(monkeypatch, decision):
    monkeypatch.setattr(recording, 'time', SimpleNamespace(monotonic=lambda: 11.0))
    monkeypatch.setattr(recording, 'state', lambda node: {'active': 'previous reference'})
    events = []
    class Store:
        def emit(self, kind, **values): events.append((kind, values))
        def close(self, clean): events.append(('session_end', {'clean': clean}))
    recorder = recording.Recorder.__new__(recording.Recorder)
    recorder.node = object(); recorder.until = 10.0; recorder.transaction = True
    recorder.pending_decision = False; recorder.pending_tag = {'key': ['world', 0, 0, 'drone_0', 3]}
    recorder.active = True; recorder.store = Store()
    recorder.prepared(True)
    recorder.deferred()
    assert recorder.active and events[-1][0] == 'candidate_defer'
    if decision == 'activate': recorder.activated(recorder.pending_tag, True)
    elif decision == 'cancel': recorder.cancelled(recorder.pending_tag)
    else: recorder.close()
    kinds = [kind for kind, _ in events]
    assert kinds == ['candidate_ready', 'candidate_defer', 'candidate_activate' if decision == 'activate' else 'candidate_cancel', 'session_end']
    assert not recorder.active and not recorder.pending_decision
    assert events[-1][1]['clean']


def test_interrupted_callback_or_transaction_cannot_be_marked_clean():
    endings = []
    recorder = recording.Recorder.__new__(recording.Recorder)
    recorder.active = True; recorder.pending_decision = False; recorder.pending_tag = None
    recorder.transaction = True
    recorder.store = SimpleNamespace(callback=7, close=lambda clean: endings.append(clean))
    recorder.close()
    assert endings == [False]
