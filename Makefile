CXX      := g++
CXXSTD   := -std=c++14
WARN     := -Wall -Wextra -pedantic
OPT      := -O2
CXXFLAGS := $(CXXSTD) $(WARN) $(OPT)
LDFLAGS  :=
LDLIBS   :=

SRCDIR   := src
BUILDDIR := obj
TARGET   := lshaped

GUROBI_HOME ?= $(firstword $(wildcard /opt/gurobi*/linux64 \
                                      /usr/local/gurobi*/linux64 \
                                      $(HOME)/gurobi*/linux64))
ifeq ($(GUROBI_HOME),)
$(error Gurobi not found. Set GUROBI_HOME=/path/to/gurobiXXX/linux64)
endif

GRB_SO    := $(filter-out %_light.so,$(wildcard $(GUROBI_HOME)/lib/libgurobi[0-9]*.so))
GRB_VER   := $(patsubst lib%.so,%,$(notdir $(firstword $(GRB_SO))))

GRB_INC   := -isystem $(GUROBI_HOME)/include
GRB_LDF   := -L$(GUROBI_HOME)/lib -Wl,-rpath,$(GUROBI_HOME)/lib
GRB_LIBS  := -lgurobi_c++ -l$(GRB_VER)

SRCS := $(wildcard $(SRCDIR)/*.cpp)
OBJS := $(patsubst $(SRCDIR)/%.cpp,$(BUILDDIR)/%.o,$(SRCS))
DEPS := $(OBJS:.o=.d)

.PHONY: all run debug clean

all: $(TARGET)

$(TARGET): $(OBJS)
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $(GRB_LDF) $^ -o $@ $(LDLIBS) $(GRB_LIBS)

$(BUILDDIR)/%.o: $(SRCDIR)/%.cpp | $(BUILDDIR)
	$(CXX) $(CXXFLAGS) $(GRB_INC) -MMD -MP -c $< -o $@

$(BUILDDIR):
	mkdir -p $(BUILDDIR)

INSTANCE ?= instances/two-stage/fxm2_6.smps

run: $(TARGET)
	./$(TARGET) $(INSTANCE)

debug:
	$(MAKE) clean
	$(MAKE) OPT="-g -O0 -fsanitize=address,undefined" \
	        LDFLAGS="-fsanitize=address,undefined"

clean:
	rm -rf $(BUILDDIR) $(TARGET)

-include $(DEPS)
