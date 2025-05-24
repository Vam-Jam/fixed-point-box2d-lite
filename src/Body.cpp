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

#include "box2d-lite/Body.h"

#include <float.h>

Body::Body()
{
	position.Set(fpm::fixed_16_16(0.0f), fpm::fixed_16_16(0.0f));
	rotation = fpm::fixed_16_16(0.0f);
	velocity.Set(fpm::fixed_16_16(0.0f), fpm::fixed_16_16(0.0f));
	angularVelocity = fpm::fixed_16_16(0.0f);
	force.Set(fpm::fixed_16_16(0.0f), fpm::fixed_16_16(0.0f));
	torque = fpm::fixed_16_16(0.0f);
	friction = fpm::fixed_16_16(0.2f);

	width.Set(fpm::fixed_16_16(1.0f), fpm::fixed_16_16(1.0f));
	mass = fpm::fixed_16_16(FLT_MAX);
	invMass = fpm::fixed_16_16(0.0f);
	I = fpm::fixed_16_16(FLT_MAX);
	invI = fpm::fixed_16_16(0.0f);
}

void Body::Set(const Vec2& w, fpm::fixed_16_16 m)
{
	position.Set(fpm::fixed_16_16(0.0f), fpm::fixed_16_16(0.0f));
	rotation = fpm::fixed_16_16(0.0f);
	velocity.Set(fpm::fixed_16_16(0.0f), fpm::fixed_16_16(0.0f));
	angularVelocity = fpm::fixed_16_16(0.0f);
	force.Set(fpm::fixed_16_16(0.0f), fpm::fixed_16_16(0.0f));
	torque = fpm::fixed_16_16(0.0f);
	friction = fpm::fixed_16_16(0.2f);

	width = w;
	mass = m;

	if (mass < fpm::fixed_16_16(FLT_MAX))
	{
		invMass = fpm::fixed_16_16(1.0f) / mass;
		I = mass * (width.x * width.x + width.y * width.y) / fpm::fixed_16_16(12.0f);
		invI = fpm::fixed_16_16(1.0f) / I;
	}
	else
	{
		invMass = fpm::fixed_16_16(0.0f);
		I = fpm::fixed_16_16(FLT_MAX);
		invI = fpm::fixed_16_16(0.0f);
	}
}
