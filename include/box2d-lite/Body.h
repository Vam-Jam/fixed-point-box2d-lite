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
	void Set(const Vec2& w, fixed_float m);

	void AddForce(const Vec2& f)
	{
		force += f;
	}

	Vec2 position;
	fixed_float rotation;

	Vec2 velocity;
	fixed_float angularVelocity;

	Vec2 force;
	fixed_float torque;

	Vec2 width;

	fixed_float friction;
	fixed_float mass, invMass;
	fixed_float I, invI;
};

#endif
