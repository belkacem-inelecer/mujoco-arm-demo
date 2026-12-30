# Standard feature development workflow

**One implementation issue → one fresh branch → one pull request → verified merge into `main`.**

Apply this process to every feature, fix and documentation change. Keep `main` working. Never develop directly on it or push changes to it directly.

| Stage | Ready to move on when… |
| --- | --- |
| Define | The issue describes the problem and how to verify success. |
| Plan | The work fits one reviewable change that can ship independently. |
| Branch | A new branch starts from up-to-date `main`. |
| Develop | The implementation, tests and documentation cover the issue. |
| Validate | Each acceptance criterion has evidence and existing behavior still works. |
| Review | The pull request links the issue and all required reviews and checks pass. |
| Merge | The merged change works on `main`, the issue is closed and the branch is retired. |

## Matt Pocock skills in execution order

In Codex, type `$` and select a skill. Send each prompt in chat, one at a time. Run the Git commands in your terminal. The table shows skill order. The numbered sections below cover the Git and GitHub steps.

**Once per repository**, run `$setup-matt-pocock-skills` to configure the issue tracker, triage labels and documentation conventions. Finish setup before asking skills to publish issues. This guide assumes GitHub Issues.

| Order | When | Example Codex prompt |
| --- | --- | --- |
| 1 | Clarify a new idea before creating an issue | `$grill-me Help me define [feature]. Ask one question at a time about scope, edge cases and success criteria.` |
| 2 | For work spanning several sessions, publish the agreed plan as a tracking issue | `$to-spec Turn our decisions into a specification with testable acceptance criteria.` |
| 3 | Split a large spec into implementation issues | `$to-tickets Split spec #40 into independently testable issues and record which issues block others.` |
| 4 | Select one unblocked issue and create its branch using step 2 below | `$implement Work only on issue #42 on the current feature branch. Stop before pushing or opening a PR.` |
| 5 | After any further edits, review the entire branch before pushing | `$code-review Compare this branch with the merge base of origin/main. Check issue #42 and repository standards.` |
| 6 | Prepare the PR description using actual test results | `$pr Draft the PR body for issue #42. Include Closes #42, before-and-after evidence, risks and rollback. Do not publish yet.` |
| 7 | After review, merge and verification, reflect in the same session | `$retro What checks or documentation would prevent the problems we encountered?` |

### Choose the right starting point

- **Small feature:** Clarify the idea, open one issue manually in step 1, then create its branch. Skip the separate spec and ticket breakdown.
- **Large feature:** Keep the interview, `$to-spec` and `$to-tickets` in one conversation. Use the published issues directly. Start a fresh session for each implementation issue, giving Codex its number and parent spec. Repeat the branch-to-merge cycle for each issue. Use `$implement` per issue because `$implement-spec` combines tickets on a shared integration branch.
- **Incoming request:** Use `$triage Assess issue #42 and identify missing information.` Tickets created by `$to-tickets` are already prepared for implementation.
- **Existing issue with clear criteria:** Go straight to branch creation. For a hard-to-reproduce bug, use `$diagnosing-bugs Reproduce issue #42 and isolate the cause.` on its branch before implementing a fix.

### What happens during implementation?

`$implement` reads the issue and its spec, uses `$tdd` where possible, runs tests, commits locally and invokes `$code-review` on the session's commits. It can also commit review fixes. Confirm the current branch and check for unrelated changes **before** invoking it.

For direct control over one behavior, use `$tdd Write a failing test for [behavior], make it pass, then refactor.` Repeat for each behavior, commit manually and run `$code-review` on the complete diff. Skill reviews complement required PR approvals.

## After the v1.0.0 roadmap

Once all roadmap tickets through #46 and master issue #1 are complete, revisit [backlog issue #76](https://github.com/belkacem-inelecer/mujoco-arm-demo/issues/76). Use `$grilling` to evaluate each [proposal](MODULAR_ARCHITECTURE.md#deferred-architecture-review) against the released code. Record decisions with `$domain-modeling`. Use `$to-spec` and `$to-tickets` only for approved changes, then follow the usual branch and review workflow.

## Before you start

Review the [project coding standards](CODING_STANDARDS.md) for the files you will change.

Run commands from the repository root. The examples use GitHub CLI (`gh`) and Bash. Replace example values such as `42`, `short-name` and file paths with your own. Issue numbers and pull request numbers can differ.

```bash
gh auth status
git remote -v
git config user.name
git config user.email
```

If needed, sign in with `gh auth login --web`. Set missing Git identity values using `git config --local user.name "Your Name"` and `git config --local user.email "your verified email"`.

## 1. Open an issue and plan the work

Search for existing work first. If a planning skill already published the issue, use its number and skip manual creation. Reuse an open issue if it already covers the change. Otherwise, choose **Issues → New issue** on GitHub or use the CLI.

```bash
gh issue list --state all --search "feature keywords"
gh issue create
```

Give the issue a short title describing the desired outcome. Use this template for its body.

```markdown
## Problem and goal
Who is affected? What happens today? What should happen instead?

## Scope
- Included
- Out of scope

## Acceptance criteria
- [ ] Given the normal starting state, when the user acts, the expected result occurs.
- [ ] A relevant edge case or failure is handled as specified.
- [ ] Existing behavior that must be preserved still works.

## Plan
- Affected components and dependencies
- Implementation steps in order
- Tests and documentation to add or update
- Risks and how to undo the change
```

Replace the prompts with observable outcomes. If a feature needs several independently deliverable changes, use a parent issue to track them. Create a separate implementation issue, branch and PR for each. Close the parent only after verifying the complete feature.

## 2. Create a clean branch

Run `git status --short`. If it shows changes, save them on the branch where they belong before continuing. Untracked files can follow you across branches.

```bash
git switch main
git pull --ff-only origin main
git switch -c feature/42-short-name
git status -sb
```

Use `feature/<issue>-<short-name>`, `fix/<issue>-<short-name>` or `docs/<issue>-<short-name>`. If the fast-forward fails, investigate the divergent history before branching. Never reuse a merged branch for another issue.

## 3. Develop and test in small steps

1. Record the baseline. For a bug, reproduce it before making changes.
2. Turn an acceptance criterion into a test or a repeatable manual check.
3. Implement the smallest change that meets that criterion. Run the check and repeat for the remaining criteria.
4. Update affected documentation and examples. Track unrelated discoveries in separate issues.

For code changes, run the repository test suite in the project environment.

```bash
python -m unittest discover -v
```

Also exercise affected workflows end to end. Check both success and failure cases. For documentation-only changes, verify paths, links, commands and formatting. Record expected and actual results. Explain any skipped checks and resolve gaps in required verification before merging.

## 4. Commit and publish the branch

If `$implement` already committed the work, review it with `git log --oneline origin/main..HEAD` and `git diff origin/main...HEAD`, then go straight to the push command.

A commit records a snapshot locally. Pushing makes the branch available on GitHub. Stage only files that belong to the issue.

```bash
git status --short
git add -- path/to/changed-file path/to/test-file
git diff --cached --check
git diff --cached
git commit -m "Describe the change in one sentence (#42)"
git push -u origin HEAD
```

Repeat for each logical change. After the first push, use `git push` on the same branch.

## 5. Open a pull request against main

Run the following from the feature branch. Use the issue number in the PR body so GitHub closes the correct issue when the PR merges into the default branch.

```bash
gh pr create --draft --base main
```

### Pull request template

Paste the reviewed `$pr` draft into the PR body, or fill in this template manually.

```markdown
Closes #42

## Summary
Show the change with a short before-and-after example or diagram.

## Evidence
Before and after results for the affected behavior

| Acceptance criterion | Test or manual steps | Expected | Actual |
| --- | --- | --- | --- |
| | | | |

## Merge Danger
Is the change reversible? Which workflows could break? How can we roll back?
```

Use `Refs #<parent-number>` for a parent tracking issue. Reserve `Closes` for the implementation issue completed by this PR.

## 6. Review and validate the final version

With a clean working tree on the feature branch, bring in changes from main and inspect the complete PR diff.

```bash
git fetch origin
git merge origin/main
git diff --stat origin/main...HEAD
git diff --check origin/main...HEAD
```

Resolve any conflicts and finish the merge before proceeding. Rerun relevant tests, push updates and refresh the PR evidence. Mark a draft ready with `gh pr ready`, request review and inspect `gh pr checks`. If there is no CI, document local verification in the PR.

**Merge only when all applicable items are complete.**

- [ ] The diff contains only work for the linked issue.
- [ ] Every acceptance criterion has passing evidence on the latest revision.
- [ ] Existing workflows still work and the documentation matches the change.
- [ ] Required checks and approvals pass, with no unresolved review concerns.
- [ ] The branch has no merge conflicts and the rollback plan is clear.

## 7. Merge, verify and clean up

From the approved feature branch, squash the PR into a single commit and delete the merged branch.

```bash
gh pr merge --squash --delete-branch
```

Wait for GitHub to confirm the merge, especially when a merge queue is enabled. Then update your local copy.

```bash
git switch main
git pull --ff-only origin main
git status -sb
gh issue view 42
```

Repeat the key acceptance check on updated `main`. Confirm the issue closed and update the parent checklist if applicable. Start the next issue from a fresh branch.

### If verification fails after merging

Open a regression issue and create a new fix branch from updated `main`. To undo a squash merge, identify the merged commit with `git log --oneline` and run `git revert <squash-commit-sha>` on the fix branch. Test the recovery and submit it through the same PR process. Preserve shared history.
