CC ?= gcc
MINGW_CC ?= x86_64-w64-mingw32-gcc
CFLAGS = -std=c11 -O2 -Wall -Wextra -Werror -Wpedantic -Iinclude
SRCS = src/melfield_ekf.c src/melfield_traj.c src/melfield_ctrl.c
API_SRCS = $(SRCS) src/melfield_c_api.c

.PHONY: all test dll so clean

all: test so dll

build:
	mkdir -p build

test: build
	$(CC) $(CFLAGS) -g -fsanitize=address,undefined $(SRCS) tests/test_core.c -lm -o build/test_core
	./build/test_core

so: build
	$(CC) $(CFLAGS) -fPIC -shared $(API_SRCS) -lm -o build/libmelfield_ap.so

dll: build
	$(MINGW_CC) $(CFLAGS) -shared $(API_SRCS) -lm -o build/melfield_ap.dll

clean:
	rm -rf build
