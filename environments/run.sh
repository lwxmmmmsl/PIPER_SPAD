#!/bin/bash
# Execute instead of source: parent terminal and its active environment stay intact.
if [[ "${BASH_SOURCE[0]}" != "$0" ]]; then
    echo '请直接执行 environments/run.sh，不要 source。' >&2
    return 2
fi
exec /usr/bin/python3 -I "$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/runner.py" "$@"
