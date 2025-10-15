# COMPILER AND FLAGS
CC=g++
CFLAGS=-std=c++11 -Wall

# DETECT OS
UNAME := $(shell uname -s)
ifeq ($(OS),Windows_NT) # Windows (MinGW GCC)
	EXE_EXT=.exe
	RM=del /Q
#REVIEW: Lookup for the correct path for allegro.
	AL_CFLAGS=
	AL_LIBS=-lallegro_main -lallegro -lallegro_primitives
else # Unix (Linux and macOS)
	EXE_EXT=
	RM=rm -f
	PKG_CFLAGS_ALLEGRO := $(shell pkg-config --cflags \
                        2>/dev/null || echo "")
	PKG_LIBS_ALLEGRO := $(shell pkg-config --libs \
                        allegro-5 allegro_main-5 allegro_primitives-5 \
						 2>/dev/null || \
                        echo "-lallegro -lallegro_main -lallegro_primitives")

	AL_CFLAGS:=$(PKG_CFLAGS_ALLEGRO)
	AL_LIBS:=$(PKG_LIBS_ALLEGRO)
endif

# FOLDERS
bin_path=bin
build_path=obj
include_path=include
src_path=src
tests_path=tests

# EXECUTABLE FILENAME
exec=game$(EXE_EXT)
test_exec=tests$(EXE_EXT)

# AUTOMATICALLY SEARCH FOR SOURCE AND OBJECT FILES
APP_SRCS := $(wildcard $(src_path)/*.cpp) \
			$(wildcard $(src_path)/collision/*.cpp) \
			$(wildcard $(src_path)/physics/*.cpp) \
			$(wildcard $(src_path)/vec/*.cpp)
APP_OBJS := $(patsubst $(src_path)/%.cpp,$(build_path)/%.o,$(APP_SRCS))
APP_LIB_OBJS := $(filter-out $(build_path)/main.o,$(APP_OBJS))

TEST_SRCS := $(wildcard $(tests_path)/*.cpp) \
			 $(wildcard $(tests_path)/collision/*.cpp) \
			 $(wildcard $(tests_path)/observer/*.cpp) \
			 $(wildcard $(tests_path)/physics/*.cpp) \
			 $(wildcard $(tests_path)/vec/*.cpp)
TEST_OBJS := $(patsubst $(tests_path)/%.cpp,$(build_path)/%.o,$(TEST_SRCS))

# PHONY TARGETS
.PHONY: all run_tests build_docs clean


build:$(bin_path)/$(exec)

all:$(bin_path)/$(exec)

$(bin_path)/$(exec): $(APP_OBJS)
	$(CC) $(CFLAGS) $^ $(AL_LIBS) -o $@

$(build_path)/%.o: $(src_path)/%.cpp
	$(CC) $(CFLAGS) $(AL_CFLAGS) -c $< -I $(include_path) -o $@

$(build_path)/%.o: $(tests_path)/%.cpp
	$(CC) $(CFLAGS) $(AL_CFLAGS) -c $< -I $(include_path) -o $@

# TESTS
run_tests: $(bin_path)/$(test_exec)
	./$(bin_path)/$(test_exec)

$(bin_path)/$(test_exec): $(TEST_OBJS) $(APP_LIB_OBJS)
	$(CC) $(CFLAGS) $^ $(AL_LIBS) -o $@

# CLEAN ALL
clean:
ifeq ($(OS), Windows_NT)
	$(RM) $(bin_path)\* $(build_path)\*.o

else
	$(RM) $(bin_path)/* $(build_path)/*.o \
						$(build_path)/collision/*.o \
						$(build_path)/observer/*.o \
						$(build_path)/physics/*.o \
						$(build_path)/vec/*.o 
endif
