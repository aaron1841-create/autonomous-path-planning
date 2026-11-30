# 빌드와 테스트를 한 단어로 돌리기 위한 Makefile.
# 컨테이너 안에서 실행한다 (docker compose exec lab bash).
#
#   make run     예제 실행 (C, Python)
#   make test    유닛 테스트 (C, Python)
#   make debug   디버그 심볼을 넣어 빌드 (VS Code의 F5가 쓴다)
#   make clean   빌드 산출물 정리
#
# 실행 파일은 `*.out`으로 만든다. .gitignore가 그것만 걸러낸다.

ifeq ($(origin CC),default)
CC = gcc
endif
CC ?= gcc
CFLAGS ?= -std=c17 -Wall -Wextra -O2
LDLIBS ?= -lm
# 디버그 빌드: 최적화를 끄고 심볼을 남긴다 (VS Code의 F5가 이 결과물을 쓴다).
# `-I`는 아래 패턴 규칙이 대상 파일의 폴더로 붙인다. 여기서 고정하지 않는다.
DEBUGFLAGS ?= -std=c17 -Wall -Wextra -g -O0

.PHONY: all run run-c run-py benchmark test test-c test-py debug clean

all: test

run: run-c run-py

run-c: src/main.out
	@./src/main.out

run-py:
	@python3 src/main.py

benchmark: src/benchmark.out
	@/usr/bin/python3 scripts/benchmark.py --mode small --compiler "$(CC)" --compile-flags "$(CFLAGS)"

test: test-c test-py

test-c: tests/test_sort.out tests/test_planner_common.out tests/test_astar.out tests/test_rrt.out tests/test_prm.out
	@./tests/test_sort.out
	@./tests/test_planner_common.out
	@./tests/test_astar.out
	@./tests/test_rrt.out
	@./tests/test_prm.out

test-py: src/benchmark.out
	@python3 -m unittest discover -s tests -v

debug: src/main.debug.out

# 파일 하나를 그 자리에서 빌드한다. 같은 폴더의 .c를 함께 링크하므로 헤더에
# 선언만 있고 구현이 옆 파일에 있어도 된다. 대신 **한 폴더에 main은 하나만** 둔다.
#   %.out        실행용 (Code Runner의 ▶ 버튼이 이 규칙을 부른다)
#   %.debug.out  디버그용 (VS Code의 "C 디버그 (현재 파일)"이 부른다)
# 명시 규칙(tests/test_sort.out 등)이 있으면 그쪽이 우선한다.
%.out: %.c
	$(CC) $(CFLAGS) -I$(@D) -o $@ $(wildcard $(@D)/*.c)

%.debug.out: %.c
	$(CC) $(DEBUGFLAGS) -I$(@D) -o $@ $(wildcard $(@D)/*.c)

tests/test_sort.out: tests/test_sort.c src/sort.c src/sort.h
	$(CC) $(CFLAGS) -Isrc -o $@ tests/test_sort.c src/sort.c

tests/test_planner_common.out: tests/test_planner_common.c src/planner_common.c src/planner_common.h
	$(CC) $(CFLAGS) -Isrc -o $@ tests/test_planner_common.c src/planner_common.c $(LDLIBS)

tests/test_astar.out: tests/test_astar.c src/astar.c src/astar.h src/planner_common.c src/planner_common.h
	$(CC) $(CFLAGS) -Isrc -o $@ tests/test_astar.c src/astar.c src/planner_common.c $(LDLIBS)

tests/test_rrt.out: tests/test_rrt.c src/rrt.c src/rrt.h src/planner_common.c src/planner_common.h
	$(CC) $(CFLAGS) -Isrc -o $@ tests/test_rrt.c src/rrt.c src/planner_common.c $(LDLIBS)

tests/test_prm.out: tests/test_prm.c src/prm.c src/prm.h src/planner_common.c src/planner_common.h
	$(CC) $(CFLAGS) -Isrc -o $@ tests/test_prm.c src/prm.c src/planner_common.c $(LDLIBS)

src/benchmark.out: src/benchmark.c src/astar.c src/astar.h src/rrt.c src/rrt.h src/prm.c src/prm.h src/planner_common.c src/planner_common.h
	$(CC) $(CFLAGS) -Isrc -DBENCHMARK_COMPILER='"$(CC)"' -DBENCHMARK_BUILD_FLAGS='"$(CFLAGS)"' -o $@ src/benchmark.c src/astar.c src/rrt.c src/prm.c src/planner_common.c $(LDLIBS)

clean:
	rm -f src/*.out tests/*.out
	rm -rf src/__pycache__ tests/__pycache__ scripts/__pycache__
