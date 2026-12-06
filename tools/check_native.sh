#!/bin/sh
# Syntax-checks the shim against a minimal stub of the Box2D 2.4 API (tools/stub).
# This validates the generator output only; the real check is building against Box2D 2.4.2.
cd "$(dirname "$0")/../native/src" && \
g++ -std=c++11 -fsyntax-only -Wall -Wextra -I../../tools/stub lugh_box2d_support.cpp lugh_box2d_generated.cpp && echo "native shim: syntax OK"
