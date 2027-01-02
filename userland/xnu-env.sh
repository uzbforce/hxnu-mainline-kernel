# shellcheck shell=bash
# Source this (from bash) before building the iOS 16.5 user space on Linux.
# The shared environment is kernel/env.sh; userland/userland/build.sh sources
# ../xnu-env.sh by the name the earlier layout gave this file.
_HAKIOS_REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
export XNU_SRC=${XNU_SRC:-$(cd "$_HAKIOS_REPO/.." && pwd)/xnu-12377-hakios}
export THEOS=${THEOS:-$(cd "$_HAKIOS_REPO/.." && pwd)/tools/theos}
export DARWIN_SDK=${DARWIN_SDK:-$THEOS/sdks/iPhoneOS16.5.sdk}
# shellcheck source=../kernel/env.sh
source "$_HAKIOS_REPO/kernel/env.sh"
export LDID=${LDID:-$THEOS/toolchain/linux/iphone/bin/ldid}
