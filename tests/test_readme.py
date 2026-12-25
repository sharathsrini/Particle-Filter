"""The README may only state what examples/limits.py measured."""
import copy
import json
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "examples"))
import limits  # noqa: E402

SAVED = json.loads(limits.SAVED.read_text())


def test_readme_and_saved_numbers_agree():
    assert limits.disagreements(SAVED) == []


def test_a_changed_number_in_the_readme_is_noticed(tmp_path, monkeypatch):
    text = limits.README.read_text()
    published = f"{SAVED['kalman']['restart']['found']['hits']} runs"
    assert published in limits.in_readme()
    altered = tmp_path / "README.md"
    altered.write_text(text.replace(published, "199 runs"))
    monkeypatch.setattr(limits, "README", altered)
    assert limits.disagreements(SAVED)


def test_a_changed_result_is_noticed():
    assert limits.moved(SAVED, SAVED) == []
    other = copy.deepcopy(SAVED)
    other["cloud"]["anywhere"]["500"]["found"]["hits"] -= 11
    other["tracking"]["kalman"]["error"]["median"] *= 2
    assert len(limits.moved(SAVED, other)) == 2


def test_a_sentence_that_stops_being_true_is_noticed():
    other = copy.deepcopy(SAVED)
    other["overconfident"]["0.5"]["readings"]["cloud"]["found"]["hits"] = 200
    assert limits.true_sentences(other) == ["recovery ruins good tracking"]
    assert limits.disagreements(other)


def test_enough_runs():
    assert SAVED["runs"] >= 200 and SAVED["seeds"] == [1, SAVED["runs"]]
