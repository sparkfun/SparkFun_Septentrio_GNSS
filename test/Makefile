# Desktop unit tests. Usage: make
CXX ?= g++
CXXFLAGS = -std=c++11 -Wall -Wextra -g -DSFE_SEPTENTRIO_GNSS_NATIVE -I../src -fsanitize=address,undefined
LIB = ../src/septentrio_GNSS.cpp ../src/septentrio_GNSS_messages.cpp ../src/rtcmDataFields.cpp ../src/sfe_debug.cpp
# Rebuild the tests whenever the library changes
DEPS = $(LIB) $(wildcard ../src/*.h ../src/*.inc ../src/*/*.h)

all: test_sbf_blocks test_receiver_sim test_fuzz test_fuzz_rtcm
	./test_sbf_blocks
	./test_receiver_sim
	./test_fuzz
	./test_fuzz_rtcm

test_sbf_blocks: test_sbf_blocks.cpp $(DEPS)
	$(CXX) $(CXXFLAGS) $< ../src/sfe_debug.cpp -o $@

test_receiver_sim: test_receiver_sim.cpp $(DEPS)
	$(CXX) $(CXXFLAGS) $< $(LIB) -o $@

test_fuzz: test_fuzz.cpp $(DEPS)
	$(CXX) $(CXXFLAGS) -O1 $< $(LIB) -o $@

test_fuzz_rtcm: test_fuzz_rtcm.cpp $(DEPS)
	$(CXX) $(CXXFLAGS) -O1 $< ../src/rtcmDataFields.cpp ../src/sfe_debug.cpp -o $@

# Requires ref.txt: pyrtcm's decoding of its sample data - see rtcm_xval.py
xval: test_rtcm_xval
	./test_rtcm_xval ref.txt > cpp.txt && python3 rtcm_xval.py ref.txt cpp.txt

test_rtcm_xval: test_rtcm_xval.cpp $(DEPS)
	$(CXX) $(CXXFLAGS) $< ../src/rtcmDataFields.cpp ../src/sfe_debug.cpp -o $@

clean:
	rm -f test_sbf_blocks test_receiver_sim test_fuzz test_fuzz_rtcm test_rtcm_xval cpp.txt

.PHONY: all xval clean
