#!/bin/sh
# shoot.sh name "#scene,seconds,..." : a picture of the page at a moment
P="${OUT:-$PWD/target}"
timeout 60 "/c/Program Files/Google/Chrome/Application/chrome.exe" --headless=new --user-data-dir="$P/chrome-$1" --use-angle=swiftshader --enable-unsafe-swiftshader --hide-scrollbars --window-size=1280,760 --virtual-time-budget=4000 --screenshot="$P/$1.png" "file:///$PWD/target/softcore-demo.html$2" 2>&1 | grep -iE "error|exception" | grep -viE "gcm|registration|usb|task_manager|dbus" | head -3
