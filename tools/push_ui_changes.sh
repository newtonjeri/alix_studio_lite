#!/usr/bin/env bash
# Push the UI work (v2.0.0 - v2.30.0, Alix_Studi_lite_ui_update) to GitHub through the git repository ~/alix_studio_lite,
# committed and pushed under YOUR GitHub account (not the one the repository was cloned with).
# The trimmed working copy has no .git of its own, so its changed files are copied into the repository, on a new
# branch made from the branch the repository is on, then committed and pushed. Nothing is copied or pushed before you
# answer "y". Other uncommitted changes in the repository (e.g. Resources/Projects/...) are left as they are and are
# NOT committed.
#
#   bash tools/push_ui_changes.sh            # branch ui-v2.30 (default)
#   bash tools/push_ui_changes.sh my-branch  # another branch name
set -euo pipefail

SRC="$HOME/Documents/Alix_Studi_lite_ui_update"
REPO="$HOME/alix_studio_lite"
BRANCH="${1:-ui-v2.30}"
DIRS=(src tools docs tests)

cd "$REPO"
git rev-parse --is-inside-work-tree >/dev/null
BASE="$(git rev-parse --abbrev-ref HEAD)"
ORIGIN="$(git remote get-url origin)"
echo "Repository: $REPO (on branch $BASE, remote $ORIGIN)"

if git show-ref --verify --quiet "refs/heads/$BRANCH"; then
  echo "A branch named '$BRANCH' already exists here. Run again with another name: bash tools/push_ui_changes.sh ui-v2.30b"
  exit 1
fi

# what differs between the working copy and the repository (by content; caches left out)
LIST="$(mktemp)"
trap 'rm -f "$LIST"' EXIT
for d in "${DIRS[@]}"; do
  [ -d "$SRC/$d" ] || continue
  (cd "$SRC" && find "$d" -type f ! -path '*/__pycache__/*' ! -name '*.pyc' ! -path '*/.pytest_cache/*' -print) | sort |
  while IFS= read -r f; do
    if [ ! -f "$REPO/$f" ] || ! cmp -s "$SRC/$f" "$REPO/$f"; then echo "$f"; fi
  done >> "$LIST"
done

if [ ! -s "$LIST" ]; then
  echo "Nothing differs: the repository already has these files."
  exit 0
fi

# only stop if one of the files we are about to overwrite has its own uncommitted edits in the repository
CLASH="$(while IFS= read -r f; do git status --porcelain -- "$f"; done < "$LIST" | grep -v '^??' || true)"
if [ -n "$CLASH" ]; then
  echo
  echo "These files have uncommitted edits in the repository and would be overwritten:"
  echo "$CLASH"
  echo "Commit or stash them first (git stash), then run this again. Nothing was changed."
  exit 1
fi
OTHER="$(git status --porcelain --untracked-files=no)"
if [ -n "$OTHER" ]; then
  echo
  echo "Note: these uncommitted changes are left alone and will NOT be in the commit:"
  echo "$OTHER" | sed 's/^/   /'
fi

echo
echo "These files differ from the repository and will be copied in ($(wc -l < "$LIST") files):"
sed 's/^/   /' "$LIST"

# --- your GitHub account --------------------------------------------------------------------------------
echo
read -r -p "Your GitHub username (e.g. rasikhussain): " GH_USER
[ -n "$GH_USER" ] || { echo "A GitHub username is needed. Nothing was changed."; exit 1; }
read -r -p "Your name for the commit [Rasik Hussain]: " AUTHOR_NAME
AUTHOR_NAME="${AUTHOR_NAME:-Rasik Hussain}"
read -r -p "Your email for the commit (the one on your GitHub account): " AUTHOR_EMAIL
[ -n "$AUTHOR_EMAIL" ] || { echo "An email is needed. Nothing was changed."; exit 1; }

REPO_NAME="$(basename "${ORIGIN%.git}")"
OWNER="$(basename "$(dirname "${ORIGIN%.git}")")"; OWNER="${OWNER##*:}"
echo
echo "Push to:"
echo "  1) $OWNER/$REPO_NAME  (the team repository; your account needs write access to it)"
echo "  2) $GH_USER/$REPO_NAME  (your own fork; fork it on GitHub first, then open a PR to $OWNER)"
read -r -p "Choose 1 or 2 [1]: " WHERE
case "${WHERE:-1}" in
  1) PUSH_URL="https://$GH_USER@github.com/$OWNER/$REPO_NAME.git" ;;
  2) PUSH_URL="https://$GH_USER@github.com/$GH_USER/$REPO_NAME.git" ;;
  *) echo "Stopped: nothing was changed."; exit 0 ;;
esac

echo
echo "Branch:   $BRANCH (from $BASE)"
echo "Author:   $AUTHOR_NAME <$AUTHOR_EMAIL>"
echo "Push to:  $PUSH_URL  (git will ask for the password: paste a GitHub personal access token of $GH_USER)"
read -r -p "Make the branch, copy the files, commit and push? [y/N] " ok
[ "$ok" = "y" ] || [ "$ok" = "Y" ] || { echo "Stopped: nothing was changed."; exit 0; }

git switch -c "$BRANCH"
while IFS= read -r f; do mkdir -p "$REPO/$(dirname "$f")"; cp -p "$SRC/$f" "$REPO/$f"; done < "$LIST"
while IFS= read -r f; do git add -f -- "$f"; done < "$LIST"
git status --short --untracked-files=no

GIT_AUTHOR_NAME="$AUTHOR_NAME" GIT_AUTHOR_EMAIL="$AUTHOR_EMAIL" \
GIT_COMMITTER_NAME="$AUTHOR_NAME" GIT_COMMITTER_EMAIL="$AUTHOR_EMAIL" \
git commit -q -F - <<'MSG'
ASL UI v2.0.0 - v2.30.0 (ASL NG): new look, Robot & mode, S2, Trajectory Viewer, Data Management, logs

UI work of 1-2 Dec 2026 (Alix_Studi_lite_ui_update), one release per change, each in docs/UI_CHANGELOG.md;
summary for the team: docs/ASL_UI_changes_2026-12-02.pdf. web/index.html is unchanged; tests/test_lite_ui.py passes.

- Look: macOS theme only, Butterfli logo, version chip, long help paragraphs hidden, tick-box confirmations
- Robot & mode: stand-in warning, joint enable state + Enable joints, RECOVER ALL, refresh on connect,
  speed slider sets the controllers' global speed, arm power ON/OFF, camera status
- Region Teaching: complete task opens to view; only pole, hand and UGV placement required
- S2: auto refresh, one run confirmation, POLE/HAND columns, full width, Undo/Redo, Minimize, insert below,
  30 s highlight, file name, SAVE AS, Global Point speed
- Trajectory Viewer: LEFT|RIGHT tables, filters, upload to a Program ID with status log
- Data Management: both arms side by side, download all/selected (.zip + programs.csv)
- Project Summary rearranged; Activity Logs: no noise, this session only
- tools/run_robot.sh: start Lite with the real arms

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01XSvgnNWJJGe5G87CBN3dRt
MSG

git log --format='%h %an <%ae>  %s' -1
if ! git push -u "$PUSH_URL" "$BRANCH"; then
  echo
  echo "The push failed; the commit is kept on branch $BRANCH. Check the token (it needs 'repo' scope) and that"
  echo "$GH_USER can write to that repository, then push again with:"
  echo "   cd $REPO && git push -u $PUSH_URL $BRANCH"
  exit 1
fi
echo
echo "Pushed $BRANCH as $GH_USER. Open a pull request into $OWNER:$BASE on GitHub to review and merge it."
