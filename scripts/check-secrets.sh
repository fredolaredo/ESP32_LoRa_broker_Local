#!/usr/bin/env bash
# Scan staged files for potential secrets before commit.
# Usage: scripts/check-secrets.sh  (or installed as .git/hooks/pre-commit)

PATTERNS='aio_[A-Za-z0-9]{10,}|apiv3_[A-Za-z0-9_-]{20,}|AP_PASSRHRASE\s+"[^"]{8,}"|MQTT_PASSWD\s+"[^"]{4,}"|BEGIN (RSA|EC|OPENSSH) PRIVATE KEY'

STAGED=$(git diff --cached --name-only --diff-filter=ACM)
[ -z "$STAGED" ] && exit 0

FOUND=0
for f in $STAGED; do
  [ -f "$f" ] || continue
  # skip the template and this script itself
  case "$f" in
    *.example|scripts/check-secrets.sh) continue ;;
  esac
  if git diff --cached -- "$f" | grep -Eqi "$PATTERNS"; then
    echo "ERROR: possible secret detected in staged file: $f"
    FOUND=1
  fi
done

if [ "$FOUND" -ne 0 ]; then
  echo "Commit blocked. If this is a false positive, use: git commit --no-verify"
  exit 1
fi
exit 0
