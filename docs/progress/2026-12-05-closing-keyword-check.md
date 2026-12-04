# 2026-12-05: fail on closing keywords inside sentences

## Change

- `scripts/check_issue_refs.py body` reads a pull request body and fails on a closing keyword right before an issue reference (`#5`, `owner/repo#5` or an issue URL) unless the phrase starts a paragraph or a list item. `Closes #5`, `- Fixes #5 (...)`, `- [x] Closes #5`, `Closes #170, Closes #203` and consecutive `Closes` lines stay allowed; the same words wrapped onto the next line of a sentence, or in a quoted line, are flagged.
- The `commits` check applies the same rule to commit messages, because a commit on `main` closes issues the same way.
- The `Issue references` workflow runs the `body` check on every normal pull request. It already runs on `edited`, so a body edit is checked again.
- `CLAUDE.md` and `CONTRIBUTING.md` state the rule.

## Why

The body of [#221](https://github.com/atinfinity/glim_localization/pull/221) described the earlier mistaken closes as "Merging the release PRs #154 and #202 closed #3, #5, #8, #12 and #25". GitHub read "closed #3, #5, #8, #12" as closing keywords, and merging #221 closed [#3](https://github.com/atinfinity/glim_localization/issues/3), [#5](https://github.com/atinfinity/glim_localization/issues/5), [#8](https://github.com/atinfinity/glim_localization/issues/8) and [#12](https://github.com/atinfinity/glim_localization/issues/12) again. They were reopened with a comment.

## Verification

- pytest on `scripts/tests/test_check_issue_refs.py`: 45 passed. Of 8 mutants of the new rule, 7 were caught; the one left (`:?\s*` to `:?\s+`) is covered by the `fixes:#4` test added after it.
- The `body` check over the last 100 merged pull request bodies flags only #221 (`closed #3` and a quoted `Closes #5`). The paragraph-start rule keeps the deliberate forms used in #160, #173 and #206.
- The `commits` stray-phrase check over the last 400 commits on `main` flags none.
- The other closed issues were checked: every other close came from a deliberate `Closes #N`, a manual close with a reason, or (for #18 and #187) a release PR on an issue that was done.
