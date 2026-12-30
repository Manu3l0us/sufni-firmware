# Draws the firmware's screens on a PC. Needs only make and GCC.
#   make -C tests/screens        (writes out/*.pbm; tools/render_display.py turns them into PNG files)
ROOT := ../..
OUT  ?= out
CC   := gcc
SRCS := screens.c $(ROOT)/src/fw/state_views.c $(ROOT)/src/fw/ui_draw.c

.PHONY: screens clean
screens: $(OUT)/screens
	./$< $(OUT)

$(OUT)/screens: $(SRCS) ssd1306.h $(ROOT)/src/fw/state_views.h $(ROOT)/src/fw/ui_draw.h Makefile
	mkdir -p $(OUT)
	$(CC) -std=gnu11 -g -O1 -Wall -Wextra -fsanitize=undefined -fsanitize-undefined-trap-on-error -I. -isystem $(ROOT)/external/pico-ssd1306/include $(SRCS) -o $@

clean:
	rm -rf $(OUT)
