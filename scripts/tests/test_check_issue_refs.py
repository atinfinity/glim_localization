"""check_issue_refs.py: footer references in commits and open issues closed by a release PR."""
import io
import json
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import check_issue_refs as cir  # noqa: E402

TRAILER = "Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>"


@pytest.mark.parametrize("line", ["Refs #5", "Refs: #5", "See #12", "#8", "Related: #3"])
def test_footer_reference_is_flagged(line):
    msg = f"feat(scripts): add a sweep\n\nBody text.\n\n{line}\n\n{TRAILER}\n"
    assert cir.footer_refs(msg) == [line]


@pytest.mark.parametrize("line", ["Closes #189", "Fixes: #12", "resolves #3", "Part of #210", "Related to #3"])
def test_closing_keyword_or_two_words_is_allowed(line):
    assert cir.footer_refs(f"fix(map): x\n\n{line}\n") == []


def test_mention_inside_a_sentence_is_allowed():
    msg = ("feat(scripts): add bias_offset_eval.sh for the runs of #99\n\n"
           "Derives a replay dataset with a constant offset, built as replay_drop.py does. Part of #99.\n"
           "X2 was void there because the replay ignored the key (#189).\n\n" + TRAILER)
    assert cir.footer_refs(msg) == []


def test_release_body_closing_open_issue():
    body = ("* **scripts:** classify frames ([5fe473f](https://x/commit/5fe473f)), closes "
            "[#5](https://x/issues/5)\n* **map:** voxel grid ([a767ca2](https://x)), closes [#148](https://x)\n")
    assert cir.closed_by_release(body, [5, 12]) == [5]
    assert cir.closed_by_release(body, [12]) == []


def test_release_body_two_issues_and_plain_mentions():
    body = ("* **x:** a ([abc](https://x)), closes [#5](https://x/5) [#6](https://x/6)\n"
            "* **y:** b for the runs of [#99](https://x/99) ([def](https://x))\n")
    assert cir.closed_by_release(body, [5, 6, 99]) == [5, 6]
    assert cir.closed_by_release("closes [#7]", [7]) == [7]


def run(monkeypatch, capsys, argv, stdin):
    monkeypatch.setattr(sys, "stdin", io.StringIO(stdin))
    code = cir.main(argv)
    return code, capsys.readouterr().out


def test_main_commits(monkeypatch, capsys):
    code, out = run(monkeypatch, capsys, ["x", "commits"], "\n".join(json.dumps(m) for m in ["docs: a\n\nRefs #5\n", "fix: b\n\nCloses #6\n"]))
    assert code == 1 and "'Refs #5'" in out and "#6" not in out
    assert run(monkeypatch, capsys, ["x", "commits"], json.dumps("docs: a\n") + "\n")[0] == 0


def test_main_release(monkeypatch, capsys):
    code, out = run(monkeypatch, capsys, ["x", "release", "5", "8"], "closes [#5](u), closes [#200](u)")
    assert code == 1 and "open issue #5" in out and "#200" not in out
    assert run(monkeypatch, capsys, ["x", "release"], "closes [#5](u)")[0] == 0
    assert run(monkeypatch, capsys, ["x", "release", ""], "closes [#5](u)")[0] == 0
    assert run(monkeypatch, capsys, ["x"], "")[0] == 2


@pytest.mark.parametrize("text", [
    "The description said closed #3, #5 and #8.", "This fixes #12 too.", "It was resolved: #4 earlier",
    "Done. This closed #3", "This Fixed #3", "It fixes:#4 now", "Merging the release PRs\nclosed #3 by mistake.",
    "> closed #3 earlier", "Closes #5 but this closed #6", "see closes https://github.com/a/b/issues/9 here", "This fixed a/b#7 later"])
def test_closing_keyword_in_a_sentence_is_flagged(text):
    assert cir.stray_closing(text)


@pytest.mark.parametrize("text", [
    "Closes #189", "Fixes: #12", "- Closes #3", "Closes #170, Closes #203", "Closes #5 and #6", "Closes #5 and fixes #6", "1. Closes #5", "- [x] Closes #5",
    "Summary.\n\nCloses #5", "Closes #5\nCloses #6", "Done.\n\nCloses #5\nFixes #6\n\nCo-Authored-By: x", "Intro:\n- Closes #5",
    "Closes #146 (the outcome is recorded).", "Part of #210", "closed by mistake (#3)",
    "Reopened #3 after it was closed", "the fix in #221"])
def test_closing_line_or_no_keyword_is_allowed(text):
    assert cir.stray_closing(text) == []


def test_every_stray_phrase_is_reported():
    assert cir.stray_closing("x closed #3, closed #5") == ["closed #3", "closed #5"]
    assert cir.stray_closing("Closes #5 (done)\nclosed #6 too") == ["closed #6"]


def test_main_body(monkeypatch, capsys):
    code, out = run(monkeypatch, capsys, ["x", "body"], "Summary.\n\nThis closed #3 by mistake.\n\nCloses #9\n")
    assert code == 1 and "closed #3" in out and "#9" not in out
    assert run(monkeypatch, capsys, ["x", "body"], "Part of #5\n\nCloses #9\n")[0] == 0
    code, out = run(monkeypatch, capsys, ["x", "commits"], json.dumps("fix: a\n\nIt fixes #4 too.\n") + "\n")
    assert code == 1 and "fixes #4" in out
