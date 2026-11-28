#ifndef COMPONENTS_H
#define COMPONENTS_H

#include <stdint.h>
#include <box2d/box2d.h>

#include "material.h"

/*
 * Flecs components describing a rectangle entity.
 * Sizes and positions are in meters (physics units).
 */

/* Box2D body and shape owned by the entity. */
typedef struct
{
    b2BodyId body;
    b2ShapeId shape;

} PhysicsBody;

/* Full width and height of the rectangle, in meters. */
typedef struct
{
    float width;
    float height;

} BoxSize;

/* RGBA fill color. */
typedef struct
{
    uint8_t r;
    uint8_t g;
    uint8_t b;
    uint8_t a;

} BoxColor;

/* What the rectangle is made of: drives its physics and its sound. */
typedef struct
{
    const Material *material;

} BoxMaterial;

#endif
