#pragma once
#include "types.hpp"
namespace wbc {
bool qp(const Mat& H,const V& f,const Mat& A,const V& upper,const V& lower,V& x);
}
