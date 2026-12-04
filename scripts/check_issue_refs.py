#!/usr/bin/env python3
"""Keep release PRs from closing open issues by mistake.

release-please up to 17.10.3 (release-please-action v5.0.0 bundles 17.6.0) lists an issue
reference in a commit footer (for example `Refs #5`) as "closes [#5]" in the release PR, and GitHub
closes those issues when the release PR is merged. This happened to #3, #5, #8, #12 and #25. The
release workflow now runs the release-please CLI at 17.12.0, which writes "refs"; the checks stay
as a guard (a `Closes #5` footer still closes the issue, and the release body check costs nothing).
Three checks:

  commits  Reads commit messages on stdin, one JSON string per line, and fails on a line that is only
           one word and an issue number (`Refs #5`, `See: #5`), unless the word is a
           closing keyword (`Closes #5`), which is meant to close the issue. A bare `#5`
           line is flagged too, to be safe, though it is not known to close. It also fails on a
           closing keyword used in a sentence, as `body` does.
  body     Reads a PR body on stdin and fails on a closing keyword before an issue reference
           anywhere but at the start of a paragraph or a list item (`Closes #5`,
           `Closes #5, Closes #6`). GitHub closes the issue on merge for
           any such phrase, so a sentence such as "this closed #3 by mistake" closes #3 again;
           that reopened #3, #5, #8 and #12 a second time when #221 was merged.
  release  Reads a release PR body on stdin and the open issue numbers as arguments, and fails if
           the body would close one of them.

Mentioning an issue inside a sentence ("... the runs of #99.") or as `Part of #99` stays allowed:
it is linked in the changelog, or left out, but not closed.
"""
import json
import re
import sys

CLOSING = {"close", "closes", "closed", "fix", "fixes", "fixed", "resolve", "resolves", "resolved"}
# A line that is one word (or none) and an issue number, as a footer would be. release-please
# listed `Refs #187` as "closes" but not `Part of #210` (two words), so only one word is flagged.
REF_LINE = re.compile(r"^\W*((?:[A-Za-z][\w-]*[: ]+)?)#(\d+)\W*$")
# "closes [#5](url)", or "closes [#5](url) [#6](url)" for two references on one commit.
# GitHub's closing keywords before an issue: `#5`, `owner/repo#5` or an issue URL.
KEYWORD_REF = re.compile(
    r"\b(?:close[sd]?|fix(?:e[sd])?|resolve[sd]?)\b:?\s*"
    r"(?:[\w.-]+/[\w.-]+#\d+|#\d+|https?://github\.com/[\w.-]+/[\w.-]+/issues/\d+)",
    re.IGNORECASE)
# An allowed closing phrase starts a paragraph or a list item (`- `, `* `, `1. `, `- [x] `);
# a second one may follow it after a comma or "and" (`Closes #5, Closes #6`).
LEAD = re.compile(r"^\s*(?:[-*+]\s+(?:\[[ xX]\]\s+)?|\d+[.)]\s+)?$")
NEXT = re.compile(r"^[\s,;]*(?:and\s+)?$", re.IGNORECASE)
LIST_ITEM = re.compile(r"^\s*(?:[-*+]|\d+[.)])\s")
CLOSES = re.compile(r"closes((?:[ ,]*\[#\d+\](?:\([^)]*\))?)+)")
ISSUE = re.compile(r"\[#(\d+)\]")


def footer_refs(message):
    """Return the lines of `message` that release-please would turn into "closes #N" by mistake."""
    bad = []
    for line in message.splitlines():
        m = REF_LINE.match(line.strip())
        if not m:
            continue
        words = m.group(1).replace(":", " ").split()
        if len(words) == 1 and words[0].lower() in CLOSING:
            continue
        bad.append(line.strip())
    return bad


def stray_closing(text):
    """Return the closing phrases in `text` that do not start a paragraph or a list item.

    `Closes #5`, `- Fixes #5 (the rest ...)` and `Closes #5, Closes #6` are deliberate and allowed.
    "... which closed #3" in a sentence is not, nor the same words wrapped onto the next line of
    the sentence ("Merging the release PRs\nclosed #3"), nor a quoted line ("> closed #3").
    """
    bad = []
    prev_ok = True  # start of text, after a blank line, or after an allowed closing line
    for line in text.splitlines():
        starts = prev_ok or bool(LIST_ITEM.match(line))
        prev_ok = not line.strip()
        end = None
        for m in KEYWORD_REF.finditer(line):
            if end is None and starts and LEAD.match(line[:m.start()]):
                end = m.end()
                prev_ok = not line[end:].strip()  # `Closes #5` alone on its line
                continue
            if end is not None and NEXT.match(line[end:m.start()]):
                end = m.end()
                prev_ok = not line[end:].strip()
                continue
            bad.append(m.group(0))
    return bad


def closed_by_release(body, open_issues):
    """Return the open issues that the release PR `body` would close, sorted."""
    closed = {int(n) for group in CLOSES.findall(body) for n in ISSUE.findall(group)}
    return sorted(closed & set(open_issues))


def main(argv):
    if len(argv) >= 2 and argv[1] == "commits":
        msgs = [json.loads(line) for line in sys.stdin if line.strip()]
        bad = [line for msg in msgs for line in footer_refs(msg)]
        for line in bad:
            print(f"::error::commit message line '{line}' becomes 'closes' in the release PR; "
                  "write \"Part of #N\" or mention the issue in a sentence or the PR body")
        stray = [p for msg in msgs for p in stray_closing(msg)]
        for p in stray:
            print(f"::error::commit message phrase '{p}' closes that issue when it lands on main; "
                  "reword it, or put `Closes #N` on a line of its own if it should close")
        return 1 if bad or stray else 0
    if len(argv) >= 2 and argv[1] == "body":
        stray = stray_closing(sys.stdin.read())
        for p in stray:
            print(f"::error::PR body phrase '{p}' closes that issue when the PR is merged; "
                  "reword it (for example \"was closed\" without the number next to it), or put "
                  "`Closes #N` on a line of its own if it should close")
        return 1 if stray else 0
    if len(argv) >= 2 and argv[1] == "release":
        hit = closed_by_release(sys.stdin.read(), [int(a) for a in argv[2:] if a.strip()])
        for n in hit:
            print(f"::error::merging this release PR would close open issue #{n}; reopen it right "
                  "after the merge, or close it first if it is done and re-run this check")
        return 1 if hit else 0
    print("usage: check_issue_refs.py commits < messages.jsonl | body < pr_body | release <open issue numbers...> < body",
          file=sys.stderr)
    return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv))
