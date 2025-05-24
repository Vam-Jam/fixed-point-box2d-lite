/*
* Copyright (c) 2006-2007 Erin Catto http://www.gphysics.com
*
* Permission to use, copy, modify, distribute and sell this software
* and its documentation for any purpose is hereby granted without fee,
* provided that the above copyright notice appear in all copies.
* Erin Catto makes no representations about the suitability 
* of this software for any purpose.  
* It is provided "as is" without express or implied warranty.
*/

#ifndef MATHUTILS_H
#define MATHUTILS_H

#include <assert.h>
#include <math.h>
#include <stdlib.h>
#include "fixed.hpp"
#include "math.hpp"

const fpm::fixed_16_16 k_pi { 3.141592653f };

struct Vec2
{
	Vec2() {}
	Vec2(float x, float y) : x(fpm::fixed_16_16(x)), y(fpm::fixed_16_16(y)) {}
	Vec2(fpm::fixed_16_16 x, fpm::fixed_16_16 y) : x(x), y(y) {}

	void Set(fpm::fixed_16_16 x_, fpm::fixed_16_16 y_) { x = x_; y = y_; }
	void Set(float x_, float y_) { x = fpm::fixed_16_16(x_); y = fpm::fixed_16_16(y_); }

	Vec2 operator -() { return Vec2(-x, -y); }
	
	void operator += (const Vec2& v)
	{
		x += v.x; y += v.y;
	}
	
	void operator -= (const Vec2& v)
	{
		x -= v.x; y -= v.y;
	}

	void operator *= (fpm::fixed_16_16 a)
	{
		x *= a; y *= a;
	}

	fpm::fixed_16_16 Length() const
	{
		return fpm::sqrt(x * x + y * y);
	}

	fpm::fixed_16_16 x, y;
};

struct Mat22
{
	Mat22() {}
	Mat22(fpm::fixed_16_16 angle)
	{
		fpm::fixed_16_16 c = fpm::cos(angle), s = fpm::sin(angle);
		col1.x = c; col2.x = -s;
		col1.y = s; col2.y = c;
	}

	Mat22(const Vec2& col1, const Vec2& col2) : col1(col1), col2(col2) {}

	Mat22 Transpose() const
	{
		return Mat22(Vec2(col1.x, col2.x), Vec2(col1.y, col2.y));
	}

	Mat22 Invert() const
	{
		fpm::fixed_16_16 a = col1.x, b = col2.x, c = col1.y, d = col2.y;
		Mat22 B;
		fpm::fixed_16_16 det = a * d - b * c;
		assert(det != 0.0f);
		det = fpm::fixed_16_16(1.0) / det;
		B.col1.x =  det * d;	B.col2.x = -det * b;
		B.col1.y = -det * c;	B.col2.y =  det * a;
		return B;
	}

	Vec2 col1, col2;
};

inline fpm::fixed_16_16 Dot(const Vec2& a, const Vec2& b)
{
	return a.x * b.x + a.y * b.y;
}

inline fpm::fixed_16_16 Cross(const Vec2& a, const Vec2& b)
{
	return a.x * b.y - a.y * b.x;
}

inline Vec2 Cross(const Vec2& a, fpm::fixed_16_16 s)
{
	return Vec2(s * a.y, -s * a.x);
}

inline Vec2 Cross(fpm::fixed_16_16 s, const Vec2& a)
{
	return Vec2(-s * a.y, s * a.x);
}

inline Vec2 operator * (const Mat22& A, const Vec2& v)
{
	return Vec2(A.col1.x * v.x + A.col2.x * v.y, A.col1.y * v.x + A.col2.y * v.y);
}

inline Vec2 operator + (const Vec2& a, const Vec2& b)
{
	return Vec2(a.x + b.x, a.y + b.y);
}

inline Vec2 operator - (const Vec2& a, const Vec2& b)
{
	return Vec2(a.x - b.x, a.y - b.y);
}

inline Vec2 operator * (fpm::fixed_16_16 s, const Vec2& v)
{
	return Vec2(s * v.x, s * v.y);
}

inline Mat22 operator + (const Mat22& A, const Mat22& B)
{
	return Mat22(A.col1 + B.col1, A.col2 + B.col2);
}

inline Mat22 operator * (const Mat22& A, const Mat22& B)
{
	return Mat22(A * B.col1, A * B.col2);
}

inline fpm::fixed_16_16 Abs(fpm::fixed_16_16 a)
{
	return a > fpm::fixed_16_16(0.0f) ? a : -a;
}

inline Vec2 Abs(const Vec2& a)
{
	return Vec2(fpm::abs(a.x), fpm::abs(a.y));
}

inline Mat22 Abs(const Mat22& A)
{
	return Mat22(Abs(A.col1), Abs(A.col2));
}

inline fpm::fixed_16_16 Sign(fpm::fixed_16_16 x)
{
	return x < fpm::fixed_16_16(0.0f) ? fpm::fixed_16_16(-1.0f) : fpm::fixed_16_16(1.0f);
}

inline fpm::fixed_16_16 Min(fpm::fixed_16_16 a, fpm::fixed_16_16 b)
{
	return a < b ? a : b;
}

inline fpm::fixed_16_16 Max(fpm::fixed_16_16 a, fpm::fixed_16_16 b)
{
	return a > b ? a : b;
}

inline fpm::fixed_16_16 Clamp(fpm::fixed_16_16 a, fpm::fixed_16_16 low, fpm::fixed_16_16 high)
{
	return Max(low, Min(a, high));
}

template<typename T> inline void Swap(T& a, T& b)
{
	T tmp = a;
	a = b;
	b = tmp;
}

// Random number in range [-1,1]
inline fpm::fixed_16_16 Random()
{
	fpm::fixed_16_16 r = (fpm::fixed_16_16)rand();
	r /= RAND_MAX;
	r = fpm::fixed_16_16(2.0f) * r - fpm::fixed_16_16(1.0f);
	return r;
}

inline fpm::fixed_16_16 Random(fpm::fixed_16_16 lo, fpm::fixed_16_16 hi)
{
	fpm::fixed_16_16 r = (fpm::fixed_16_16)rand();
	r /= RAND_MAX;
	r = (hi - lo) * r + lo;
	return r;
}

#endif

