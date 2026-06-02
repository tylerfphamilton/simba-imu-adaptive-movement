# Makefile

# Compiler options
CC = gcc
CXX = g++
CFLAGS = -Wall -Wextra -Werror -g
CXXFLAGS = -Wall -Wextra -g -I/usr/include/eigen3

# Source files
LIBSRCS = mmio.c pid.c motor.c servo.c rover.c steering_motor.c
CSRCS = $(LIBSRCS) main.c imu_correction.c bmi270_port.c bmi2.c bmi270.c
CXXSRCS = kalman_wrapper.cpp

# SRCS = $(LIBSRCS) main.c

# Object files
COBJS = $(CSRCS:.c=.o)
CXXOBJS = $(CXXSRCS:.cpp=.o)
OBJS = $(COBJS) $(CXXOBJS)
LIBOBJS = $(LIBSRCS:.c=.o)

LIBNAME = librover.a

# Executable file
TARGET = simba

# Compile Everything
all: $(TARGET) $(LIBNAME)

# Compile Library
$(LIBNAME): $(LIBOBJS)
	ar r $(LIBNAME) $(LIBOBJS)

# Link the program
$(TARGET): $(OBJS)
# 	$(CC) $(CFLAGS) $(OBJS) -lm -o $(TARGET)
	$(CXX) $(CXXFLAGS) $(OBJS) -lm -lpthread -o $(TARGET)

# Compile the C source files
%.o: %.c
	$(CC) $(CFLAGS) -I. -c $< -o $@

%.o: %.cpp
	$(CXX) $(CXXFLAGS) -I. -c $< -o $@

# Remove unneeded files
clean:
	rm -f $(OBJS) $(TARGET) $(LIBNAME)

cleanall: clean
	rm -f $(OBJS) $(TARGET) $(LIBNAME)
