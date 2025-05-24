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

#ifndef BODY_H
#define BODY_H

#include "MathUtils.h"
#include "fixed.hpp"

struct Body
{
	Body();
	void Set(const Vec2& w, fpm::fixed_16_16 m);

	void AddForce(const Vec2& f)
	{
		force += f;
	}

	Vec2 position;
	fpm::fixed_16_16 rotation;

	Vec2 velocity;
	fpm::fixed_16_16 angularVelocity;

	Vec2 force;
	fpm::fixed_16_16 torque;

	Vec2 width;

	fpm::fixed_16_16 friction;
	fpm::fixed_16_16 mass, invMass;
	fpm::fixed_16_16 I, invI;
};

#endif
