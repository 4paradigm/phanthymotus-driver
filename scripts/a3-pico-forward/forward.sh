#!/usr/bin/env bash
set -euo pipefail

here="$(cd -- "$(dirname -- "$0")" && pwd)"
action="${1:-}"
ip="${2:-${A3_HDU_IP:-}}"
ca="${3:-${A3_PICO_CA:-}}"
target="${A3_HDU_SSH:-$ip}"

usage() {
    printf '用法  %s {start|status|stop} [HDU_IP] [CA_FILE]\n' "$0" >&2
    exit 2
}

[[ $# -le 3 && "$target" =~ ^[[:alnum:]_][[:alnum:]_@.-]*$ ]] || usage
case "$action" in
    start)
        [[ "$ip" =~ ^[0-9]{1,3}(\.[0-9]{1,3}){3}$ ]] || usage
        if [[ ! -f "$ca" || ! -r "$ca" ]]; then
            printf '请指定可读的本地 PICO CA 文件。\n' >&2
            exit 2
        fi
        remote="/usr/bin/python3 - start $ip"
        ;;
    status|stop) remote="/usr/bin/python3 - $action" ;;
    *) usage ;;
esac

# 仅将 Python 源码送到 HDU。SSH 沿用本机的密钥、主机别名和 known_hosts。
ssh -o ConnectTimeout=7 -o StrictHostKeyChecking=yes -o ForwardAgent=no \
    -o ForwardX11=no -o ClearAllForwardings=yes -T -- "$target" "$remote" < "$here/hdu_forward.py"

if [[ "$action" == start ]]; then
    url="https://$ip:15743/onboarding"
    for attempt in 1 2 3; do
        if code="$(curl -q --silent --noproxy '*' --cacert "$ca" --connect-timeout 3 --max-time 5 \
                --output /dev/null --write-out '%{http_code}' "$url")" && [[ "$code" == 200 ]]; then
            printf '已通过 HTTPS 验证，可在头显打开\n%s\n' "$url"
            exit 0
        fi
        sleep 1
    done
    printf '配对入口未通过 HTTPS 验证。请检查 HDU 绑定地址、ADU 服务、CA 和证书中的 IP。受管转发可能仍在运行。\n' >&2
    exit 1
fi
