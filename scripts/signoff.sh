#!/bin/sh
# Add a "Signed-off-by:" trailer to the latest commit (HEAD) after you have
# reviewed it, WITHOUT starting another AI review.
#
# Usage:  scripts/signoff.sh
#
# What it does:
#   1. Refuses if anything is staged, so no unreviewed changes can slip into
#      the commit during the amend.
#   2. Refuses if HEAD has already been pushed (amending rewrites the commit).
#   3. Amends HEAD with `git commit --amend --no-edit --signoff`, with
#      CLAUDE_REVIEW=0 so the post-commit hook skips the AI review.
#   4. Renames reviews/<old-sha>.md to reviews/<new-sha>.md so the existing
#      review stays attached to the (now re-hashed) commit.
#
# The trailer uses your git user.name / user.email.

set -eu

top=$(git rev-parse --show-toplevel)
cd "$top"

if ! git rev-parse --verify -q HEAD >/dev/null; then
    echo "signoff: no commits yet" >&2
    exit 1
fi

for state in rebase-merge rebase-apply CHERRY_PICK_HEAD MERGE_HEAD; do
    if [ -e "$(git rev-parse --git-path "$state")" ]; then
        echo "signoff: a rebase/merge/cherry-pick is in progress; finish it first" >&2
        exit 1
    fi
done

if ! git diff --cached --quiet; then
    echo "signoff: there are staged changes; they would be added to the commit." >&2
    echo "         Commit or unstage them first (git restore --staged <file>)." >&2
    exit 1
fi

if [ -n "$(git branch -r --contains HEAD 2>/dev/null)" ]; then
    echo "signoff: HEAD is already on a remote branch; amending would rewrite pushed history" >&2
    exit 1
fi

name=$(git config user.name)
email=$(git config user.email)
trailer="Signed-off-by: $name <$email>"

if git log -1 --format=%B | grep -qxF "$trailer"; then
    echo "signoff: HEAD is already signed off by $name; nothing to do"
    exit 0
fi

old=$(git rev-parse --short HEAD)
CLAUDE_REVIEW=0 git commit --quiet --amend --no-edit --signoff
new=$(git rev-parse --short HEAD)

if [ -f "reviews/$old.md" ]; then
    mv "reviews/$old.md" "reviews/$new.md"
    echo "signoff: moved reviews/$old.md -> reviews/$new.md"
fi

echo "signoff: $old -> $new signed off by $name <$email> (no AI review started)"
