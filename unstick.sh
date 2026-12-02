#!/bin/bash
timeout 15 openocd -f board/esp32c5-builtin.cfg -c "init; halt; mww 0x60096004 0x00400000; resume; shutdown" 2>&1 | grep -E "Error"

