PHONY: test clean

test:
	gcc -Wall -Werror -o test_runner tests/test_pid.c main/pid.c -lm 
	./test_runner

clean:
	rm -f test_runner