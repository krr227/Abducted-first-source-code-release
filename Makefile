CC ?= gcc
CXX ?= g++

CFLAGS := -std=c11 -O2 -fno-math-errno -fno-trapping-math -Wall -Wextra -Wpedantic -I./src -I./client -I./server -I./shared -DNDEBUG
CXXFLAGS := -std=c++17 -O2 -fno-math-errno -fno-trapping-math -Wall -Wextra -Wpedantic -I./src -I./client -I./server -I./shared -DNDEBUG

TOOLCHAIN_ID := $(shell $(CC) -dumpfullversion 2>/dev/null || $(CC) -dumpversion)
TOOLCHAIN_STAMP := build/.toolchain_$(TOOLCHAIN_ID)

# Static MinGW runtime/linking so the executables run on other Windows PCs
# without requiring libgcc_s_seh-1.dll, libstdc++-6.dll, or zlib1.dll.
STATIC_LINK_FLAGS := -static -static-libgcc -static-libstdc++
CLIENT_LDFLAGS := $(STATIC_LINK_FLAGS) -mwindows -lgdi32 -luser32 -lkernel32 -lwinmm -lws2_32 -lm -lz
SERVER_LDFLAGS := $(STATIC_LINK_FLAGS) -lkernel32 -luser32 -lws2_32 -lwinmm

SRC_C := $(wildcard src/*.c)
SRC_CPP := $(wildcard src/*.cpp)
CLIENT_C := $(wildcard client/*.c) shared/net_shared.c
SERVER_C := $(wildcard server/*.c) shared/net_shared.c

SRC_OBJS_C := $(patsubst src/%.c,build/src_%.o,$(SRC_C))
SRC_OBJS_CPP := $(patsubst src/%.cpp,build/src_%.o,$(SRC_CPP))
CLIENT_EXTRA_OBJS := $(patsubst client/%.c,build/client_%.o,$(wildcard client/*.c)) build/shared_net_shared.o
SERVER_OBJS := $(patsubst server/%.c,build/server_%.o,$(wildcard server/*.c)) build/shared_net_shared.o

CLIENT_TARGET := client.exe
SERVER_TARGET := server.exe

.PHONY: all clean

all: $(CLIENT_TARGET) $(SERVER_TARGET)

build:
	mkdir -p build

$(TOOLCHAIN_STAMP): | build
	@rm -f build/.toolchain_*
	@rm -f build/*.o
	@echo $(TOOLCHAIN_ID) > $@

build/src_%.o: src/%.c $(TOOLCHAIN_STAMP) | build
	$(CC) $(CFLAGS) -c $< -o $@

build/src_%.o: src/%.cpp $(TOOLCHAIN_STAMP) | build
	$(CXX) $(CXXFLAGS) -c $< -o $@

build/client_%.o: client/%.c $(TOOLCHAIN_STAMP) | build
	$(CC) $(CFLAGS) -c $< -o $@

build/server_%.o: server/%.c $(TOOLCHAIN_STAMP) | build
	$(CC) $(CFLAGS) -c $< -o $@

build/shared_net_shared.o: shared/net_shared.c $(TOOLCHAIN_STAMP) | build
	$(CC) $(CFLAGS) -c $< -o $@

$(CLIENT_TARGET): $(SRC_OBJS_C) $(SRC_OBJS_CPP) $(CLIENT_EXTRA_OBJS)
	$(CXX) $(SRC_OBJS_C) $(SRC_OBJS_CPP) $(CLIENT_EXTRA_OBJS) -o $@ $(CLIENT_LDFLAGS)

$(SERVER_TARGET): $(SERVER_OBJS)
	$(CC) $(SERVER_OBJS) -o $@ $(SERVER_LDFLAGS)

clean:
	rm -rf build $(CLIENT_TARGET) $(SERVER_TARGET) zz.exe
