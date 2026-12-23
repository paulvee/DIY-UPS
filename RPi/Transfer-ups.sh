#!/bin/sh
set -eu

SCRIPT_DIR=$(CDPATH= cd "$(dirname "$0")" && pwd)

printf 'Pi IP address or hostname: '
read -r PI_ADDRESS
printf 'Pi username: '
read -r PI_USER

case "$PI_ADDRESS" in
  ''|*[!a-zA-Z0-9.:%_-]*)
    echo "Enter a valid IP address or hostname." >&2
    exit 1
    ;;
esac
case "$PI_USER" in
  ''|-*|*[!a-zA-Z0-9._-]*)
    echo "Enter a valid username." >&2
    exit 1
    ;;
esac

case "$PI_ADDRESS" in
  *:*) REMOTE="$PI_USER@[$PI_ADDRESS]" ;;
  *) REMOTE="$PI_USER@$PI_ADDRESS" ;;
esac

echo "Connecting to $REMOTE. SSH will request a password if needed."
scp -o ConnectTimeout=10 -o BatchMode=no -r "$SCRIPT_DIR" "$REMOTE:~/"

echo "Transferred to $REMOTE:~/RPi"
echo "Connect with SSH and run: cd ~/RPi && sudo sh Install-ups.sh"
