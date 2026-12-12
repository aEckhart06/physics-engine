#include "engine.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <unordered_map>
#include <utility>

// Inspired by Majikayo Games' CC0 simple_phys.js. Physics has no Raylib dependency.
namespace {
constexpr float epsilon = 1e-6f;
constexpr float pi = std::numbers::pi_v<float>;
void require_positive(float value, const char* name) {
    if (!std::isfinite(value) || value <= 0) throw std::invalid_argument(name);
}
void require_nonnegative(float value, const char* name) {
    if (!std::isfinite(value) || value < 0) throw std::invalid_argument(name);
}
void require_finite(Vect2 value) {
    if (!std::isfinite(value.x) || !std::isfinite(value.y))
        throw std::invalid_argument("Vector must be finite");
}
void validate(const SolverSettings& s) {
    if (s.iterations < 1) throw std::invalid_argument("Solver needs at least one iteration");
    require_nonnegative(s.linearSlop, "Invalid linear slop");
    require_nonnegative(s.baumgarteFactor, "Invalid Baumgarte factor");
    require_nonnegative(s.contactSpeed, "Invalid contact speed");
    require_nonnegative(s.restitutionThreshold, "Invalid restitution threshold");
    require_nonnegative(s.contactSoft.hertz, "Invalid contact frequency");
    require_nonnegative(s.contactSoft.dampingRatio, "Invalid contact damping");
    require_nonnegative(s.jointSoft.hertz, "Invalid joint frequency");
    require_nonnegative(s.jointSoft.dampingRatio, "Invalid joint damping");
}
struct Softness { float biasRate = 0, massScale = 1, impulseScale = 0; };
Softness softness(SoftSettings s, float dt) {
    // Zero hertz gives a rigid velocity constraint without position correction.
    if (s.hertz == 0) return {};
    const float omega = 2 * pi * std::min(s.hertz, 0.25f / dt);
    const float a1 = 2 * s.dampingRatio + dt * omega;
    const float a2 = dt * omega * a1;
    const float a3 = 1 / (1 + a2);
    return {omega / a1, a2 * a3, a3};
}
float inverse_effective_mass(const Body& a, const Body& b, Vect2 p, Vect2 axis) {
    const float ra = (p - a.pos).cross2d(axis), rb = (p - b.pos).cross2d(axis);
    return a.inverse_mass() + b.inverse_mass() + ra * ra * a.inverse_inertia()
        + rb * rb * b.inverse_inertia();
}
Vect2 solve_matrix(float a, float b, float d, Vect2 rhs) {
    const double det = double(a) * d - double(b) * b;
    if (det <= std::numeric_limits<double>::epsilon() * (double(a) * d)) return {};
    return {float((d * double(rhs.x) - b * double(rhs.y)) / det),
            float((a * double(rhs.y) - b * double(rhs.x)) / det)};
}
} // namespace

Vect2 Vect2::add(Vect2 v) const { return {x + v.x, y + v.y}; }
Vect2 Vect2::sub(Vect2 v) const { return {x - v.x, y - v.y}; }
Vect2 Vect2::scale(float s) const { return {x * s, y * s}; }
float Vect2::dot(Vect2 v) const { return x * v.x + y * v.y; }
float Vect2::cross2d(Vect2 v) const { return x * v.y - y * v.x; }
Vect2 Vect2::crossSv(float s) const { return {-s * y, s * x}; }
float Vect2::length_squared() const { return dot(*this); }
float Vect2::length() const { return std::hypot(x, y); }
Vect2 Vect2::normalized() const { const float n = length(); return n > epsilon ? scale(1 / n) : Vect2{1, 0}; }
Vect2 Vect2::rotate(float a) const {
    const float c = std::cos(a), s = std::sin(a);
    return {c * x - s * y, s * x + c * y};
}
Vect2 Vect2::rotate90CW() const { return {y, -x}; }
Vect2 Vect2::min(Vect2 v) const { return {std::min(x, v.x), std::min(y, v.y)}; }
Vect2 Vect2::max(Vect2 v) const { return {std::max(x, v.x), std::max(y, v.y)}; }
Vect2 Vect2::operator+(Vect2 v) const { return add(v); }
Vect2 Vect2::operator-(Vect2 v) const { return sub(v); }
Vect2 Vect2::operator-() const { return {-x, -y}; }
Vect2 Vect2::operator*(float s) const { return scale(s); }
Vect2& Vect2::operator+=(Vect2 v) { x += v.x; y += v.y; return *this; }
Vect2& Vect2::operator-=(Vect2 v) { x -= v.x; y -= v.y; return *this; }

AABB::AABB() : min{std::numeric_limits<float>::infinity(), std::numeric_limits<float>::infinity()},
               max{-std::numeric_limits<float>::infinity(), -std::numeric_limits<float>::infinity()} {}
AABB::AABB(Vect2 lo, Vect2 hi) : min(lo), max(hi) {}
bool AABB::overlaps(const AABB& b) const {
    return min.x <= b.max.x && max.x >= b.min.x && min.y <= b.max.y && max.y >= b.min.y;
}
void AABB::expand(Vect2 p) { min = min.min(p); max = max.max(p); }
CircleShape::CircleShape(float r, Vect2 p) : radius(r), offset(p) {
    require_positive(r, "Circle radius must be positive"); require_finite(p);
}
bool CircleShape::contains_local_point(Vect2 p) const { return (p - offset).length_squared() <= radius * radius; }
ConvexPolygonShape::ConvexPolygonShape(std::vector<Vect2> v) : vertices_(std::move(v)) {
    if (vertices_.size() < 3) throw std::invalid_argument("Polygon needs at least three vertices");
    for (auto p : vertices_) require_finite(p);
    for (std::size_t i = 0; i < vertices_.size(); ++i) {
        const Vect2 edge = vertices_[(i + 1) % vertices_.size()] - vertices_[i];
        if (edge.length() <= epsilon) throw std::invalid_argument("Polygon has a duplicate vertex");
        // All other vertices must be strictly left of every directed edge.
        for (std::size_t j = 0; j < vertices_.size(); ++j) {
            if (j == i || j == (i + 1) % vertices_.size()) continue;
            if (edge.cross2d(vertices_[j] - vertices_[i]) <= 0)
                throw std::invalid_argument("Polygon must be strictly convex and counterclockwise");
        }
        normals_.push_back(edge.rotate90CW().normalized());
    }
}
const std::vector<Vect2>& ConvexPolygonShape::vertices() const { return vertices_; }
const std::vector<Vect2>& ConvexPolygonShape::normals() const { return normals_; }
bool ConvexPolygonShape::contains_local_point(Vect2 p) const {
    for (std::size_t i = 0; i < vertices_.size(); ++i)
        if (normals_[i].dot(p - vertices_[i]) > epsilon) return false;
    return true;
}
Body::Body(Vect2 p, std::vector<Shape> shapes, float m, float inertia, bool fixed)
    : pos(p), shapes_(std::move(shapes)), static_(fixed), mass_(m), inertia_(inertia),
      inverseMass_(0), inverseInertia_(0) {
    require_finite(p);
    if (shapes_.empty()) throw std::invalid_argument("Body needs a shape");
    if (fixed) { mass_ = inertia_ = std::numeric_limits<float>::infinity(); }
    else {
        require_positive(m, "Mass must be positive"); require_positive(inertia, "Inertia must be positive");
        inverseMass_ = 1 / m; inverseInertia_ = 1 / inertia;
    }
}
std::uint64_t Body::id() const { return id_; }
bool Body::is_static() const { return static_; }
float Body::mass() const { return mass_; }
float Body::inertia() const { return inertia_; }
float Body::inverse_mass() const { return inverseMass_; }
float Body::inverse_inertia() const { return inverseInertia_; }
const std::vector<Shape>& Body::shapes() const { return shapes_; }
Vect2 Body::local_to_world(Vect2 p) const { return pos + p.rotate(theta); }
Vect2 Body::world_to_local(Vect2 p) const { return (p - pos).rotate(-theta); }
Vect2 Body::velocity_at(Vect2 p) const { return static_ ? Vect2{} : vel + (p - pos).crossSv(omega); }
AABB Body::get_aabb() const {
    AABB box;
    for (const auto& shape : shapes_) {
        if (const auto* c = std::get_if<CircleShape>(&shape)) {
            const Vect2 center = local_to_world(c->offset), r{c->radius, c->radius};
            box.expand(center - r); box.expand(center + r);
        } else {
            for (auto v : std::get<ConvexPolygonShape>(shape).vertices()) box.expand(local_to_world(v));
        }
    }
    return box;
}
bool Body::contains_point(Vect2 p) const {
    const auto local = world_to_local(p);
    for (const auto& shape : shapes_)
        if (std::visit([&](const auto& s) { return s.contains_local_point(local); }, shape)) return true;
    return false;
}
void Body::apply_impulse(Vect2 j, Vect2 p) {
    if (static_) return;
    vel += j * inverseMass_; omega += (p - pos).cross2d(j) * inverseInertia_;
}
void Body::apply_angular_impulse(float j) { if (!static_) omega += j * inverseInertia_; }
void Body::apply_force(Vect2 f, Vect2 p) {
    if (static_) return;
    force_ += f; torque_ += (p - pos).cross2d(f);
}
void Body::apply_torque(float t) { if (!static_) torque_ += t; }
void Body::integrate_velocity(Vect2 g, float dt) {
    if (static_) return;
    vel += (g + force_ * inverseMass_) * dt; omega += torque_ * inverseInertia_ * dt;
}
void Body::integrate_position(float dt) {
    if (static_) return;
    pos += vel * dt; theta += omega * dt;
}
void Body::clear_forces() { force_ = {}; torque_ = 0; }

namespace {
struct WorldShape {
    bool circle = false;
    Vect2 center;
    float radius = 0;
    std::vector<Vect2> vertices, normals;
};
struct Geometry {
    AABB bounds;
    std::vector<WorldShape> shapes;
};
Geometry geometry(const Body& body) {
    Geometry result;
    for (const auto& shape : body.shapes()) {
        WorldShape s;
        if (const auto* circle = std::get_if<CircleShape>(&shape)) {
            s.circle = true; s.radius = circle->radius; s.center = body.local_to_world(circle->offset);
            result.bounds.expand(s.center - Vect2{s.radius, s.radius});
            result.bounds.expand(s.center + Vect2{s.radius, s.radius});
        } else {
            const auto& poly = std::get<ConvexPolygonShape>(shape);
            for (auto v : poly.vertices()) {
                s.vertices.push_back(body.local_to_world(v)); result.bounds.expand(s.vertices.back());
            }
            for (auto n : poly.normals()) s.normals.push_back(n.rotate(body.theta));
        }
        result.shapes.push_back(std::move(s));
    }
    return result;
}
ContactFeature flipped(ContactFeature f) {
    return {f.typeB, f.indexB, f.typeA, f.indexA};
}
CollisionManifold circle_circle(const WorldShape& a, const WorldShape& b) {
    CollisionManifold m;
    const Vect2 delta = b.center - a.center;
    const float distance = delta.length(), radius = a.radius + b.radius;
    if (distance > radius) return m;
    m.normal = delta.normalized();
    const Vect2 surfaceA = a.center + m.normal * a.radius;
    const Vect2 surfaceB = b.center - m.normal * b.radius;
    m.points.push_back({(surfaceA + surfaceB) * 0.5f, radius - distance, {}});
    return m;
}
CollisionManifold circle_polygon(const WorldShape& c, const WorldShape& p) {
    CollisionManifold m;
    float separation = -std::numeric_limits<float>::infinity();
    std::size_t face = 0;
    for (std::size_t i = 0; i < p.vertices.size(); ++i) {
        const float d = p.normals[i].dot(c.center - p.vertices[i]);
        if (d > c.radius) return m;
        if (d > separation) { separation = d; face = i; }
    }
    const Vect2 a = p.vertices[face], b = p.vertices[(face + 1) % p.vertices.size()];
    Vect2 closest;
    ContactFeature feature{FeatureType::Circle, 0, FeatureType::Edge, std::uint32_t(face)};
    float depth;
    if (separation <= 0) {
        // Containment: use distance to the exit face, not interval overlap.
        m.normal = -p.normals[face];
        closest = c.center - p.normals[face] * separation;
        depth = c.radius - separation;
    } else {
        const float t = std::clamp((c.center - a).dot(b - a) / (b - a).length_squared(), 0.0f, 1.0f);
        closest = a + (b - a) * t;
        const Vect2 delta = closest - c.center;
        const float distance = delta.length();
        if (distance > c.radius) return m;
        m.normal = distance > epsilon ? delta * (1 / distance) : -p.normals[face];
        depth = c.radius - distance;
        if (t == 0 || t == 1) {
            feature.typeB = FeatureType::Vertex;
            feature.indexB = std::uint32_t(t == 0 ? face : (face + 1) % p.vertices.size());
        }
    }
    m.points.push_back({(c.center + m.normal * c.radius + closest) * 0.5f, depth, feature});
    return m;
}
struct FaceSeparation { float distance; std::size_t face; };
FaceSeparation face_separation(const WorldShape& a, const WorldShape& b) {
    FaceSeparation best{-std::numeric_limits<float>::infinity(), 0};
    for (std::size_t i = 0; i < a.vertices.size(); ++i) {
        float separation = std::numeric_limits<float>::infinity();
        for (auto v : b.vertices) separation = std::min(separation, a.normals[i].dot(v - a.vertices[i]));
        if (separation > best.distance) best = {separation, i};
    }
    return best;
}
struct ClipPoint { Vect2 point; ContactFeature feature; };
std::vector<ClipPoint> clip(const std::vector<ClipPoint>& points, Vect2 normal, float offset,
                            std::uint32_t refVertex, std::uint32_t incidentEdge) {
    std::vector<ClipPoint> result;
    for (const auto& p : points) if (normal.dot(p.point) - offset <= 0) result.push_back(p);
    if (points.size() == 2) {
        const float d0 = normal.dot(points[0].point) - offset;
        const float d1 = normal.dot(points[1].point) - offset;
        if ((d0 < 0 && d1 > 0) || (d0 > 0 && d1 < 0)) {
            const auto point = points[0].point + (points[1].point - points[0].point) * (d0 / (d0 - d1));
            result.push_back({point, {FeatureType::Vertex, refVertex, FeatureType::Edge, incidentEdge}});
        }
    }
    return result;
}
CollisionManifold polygon_polygon(const WorldShape& a, const WorldShape& b) {
    CollisionManifold m;
    const auto sa = face_separation(a, b), sb = face_separation(b, a);
    if (sa.distance > 0 || sb.distance > 0) return m;
    const bool referenceA = sb.distance <= sa.distance + 1e-4f;
    const WorldShape& ref = referenceA ? a : b;
    const WorldShape& inc = referenceA ? b : a;
    const std::size_t refEdge = referenceA ? sa.face : sb.face;
    const Vect2 n = ref.normals[refEdge];
    std::size_t incident = 0;
    for (std::size_t i = 1; i < inc.normals.size(); ++i)
        if (inc.normals[i].dot(n) < inc.normals[incident].dot(n)) incident = i;
    const std::size_t nextRef = (refEdge + 1) % ref.vertices.size();
    const std::size_t nextInc = (incident + 1) % inc.vertices.size();
    const Vect2 start = ref.vertices[refEdge], end = ref.vertices[nextRef];
    const Vect2 tangent = (end - start).normalized();
    std::vector<ClipPoint> points{
        {inc.vertices[incident], {FeatureType::Edge, std::uint32_t(refEdge), FeatureType::Vertex, std::uint32_t(incident)}},
        {inc.vertices[nextInc], {FeatureType::Edge, std::uint32_t(refEdge), FeatureType::Vertex, std::uint32_t(nextInc)}}};
    points = clip(points, -tangent, -tangent.dot(start), std::uint32_t(refEdge), std::uint32_t(incident));
    points = clip(points, tangent, tangent.dot(end), std::uint32_t(nextRef), std::uint32_t(incident));
    m.normal = referenceA ? n : -n;
    for (auto p : points) {
        const float separation = n.dot(p.point - start);
        if (separation <= epsilon) {
            if (!referenceA) p.feature = flipped(p.feature);
            m.points.push_back({p.point - n * (separation * 0.5f), std::max(0.0f, -separation), p.feature});
        }
    }
    return m;
}
std::vector<CollisionManifold> collide(Body& a, const Geometry& ga, Body& b, const Geometry& gb) {
    std::vector<CollisionManifold> result;
    if (!CollisionHelper::should_collide(a, b) || !ga.bounds.overlaps(gb.bounds)) return result;
    for (std::size_t i = 0; i < ga.shapes.size(); ++i) {
        for (std::size_t j = 0; j < gb.shapes.size(); ++j) {
            const auto& sa = ga.shapes[i]; const auto& sb = gb.shapes[j];
            CollisionManifold m;
            if (sa.circle && sb.circle) m = circle_circle(sa, sb);
            else if (sa.circle) m = circle_polygon(sa, sb);
            else if (sb.circle) {
                m = circle_polygon(sb, sa); m.normal = -m.normal;
                for (auto& p : m.points) p.feature = flipped(p.feature);
            } else m = polygon_polygon(sa, sb);
            if (m.points.empty()) continue;
            m.bodyA = &a; m.bodyB = &b; m.shapeA = i; m.shapeB = j;
            result.push_back(std::move(m));
        }
    }
    return result;
}
struct ContactKeyHash {
    std::size_t operator()(const ContactKey& k) const {
        std::size_t h = 0;
        const auto mix = [&](std::size_t x) { h ^= x + 0x9e3779b9 + (h << 6) + (h >> 2); };
        mix(k.bodyA); mix(k.bodyB); mix(k.shapeA); mix(k.shapeB);
        mix(static_cast<std::size_t>(k.feature.typeA)); mix(k.feature.indexA);
        mix(static_cast<std::size_t>(k.feature.typeB)); mix(k.feature.indexB);
        return h;
    }
};
} // namespace

bool CollisionHelper::should_collide(const Body& a, const Body& b) {
    if (&a == &b || (a.is_static() && b.is_static())) return false;
    if ((a.collisionMask & b.collisionMask) == 0) return false;
    if ((a.collisionMaskIgnore & b.collisionMask) == b.collisionMask) return false;
    if ((b.collisionMaskIgnore & a.collisionMask) == a.collisionMask) return false;
    return true;
}
std::vector<CollisionManifold> CollisionHelper::check_collision(Body& a, Body& b) {
    return collide(a, geometry(a), b, geometry(b));
}
std::vector<CollisionManifold> CollisionHelper::handle_collisions(const std::vector<std::unique_ptr<Body>>& bodies) {
    std::vector<Geometry> cache;
    for (const auto& b : bodies) cache.push_back(geometry(*b));
    std::vector<CollisionManifold> result;
    for (std::size_t i = 0; i < bodies.size(); ++i) {
        for (std::size_t j = i + 1; j < bodies.size(); ++j) {
            auto pair = collide(*bodies[i], cache[i], *bodies[j], cache[j]);
            for (auto& m : pair) result.push_back(std::move(m));
        }
    }
    return result;
}

Constraint::Constraint(Body& a, Body& b) : bodyA(a), bodyB(b) {
    if (&a == &b) throw std::invalid_argument("Constraint needs two different bodies");
}
ContactConstraint::ContactConstraint(Body& a, Body& b, ContactKey id, Vect2 p, Vect2 n, float depth)
    : Constraint(a, b), key(id), worldPoint(p), normal(n), penetration(depth) {}
void ContactConstraint::prepare(float dt, const SolverSettings& defaults) {
    activeSettings_ = settings.value_or(defaults); validate(activeSettings_);
    const auto& s = activeSettings_;
    tangent_ = normal.rotate90CW();
    const float kn = inverse_effective_mass(bodyA, bodyB, worldPoint, normal);
    const float kt = inverse_effective_mass(bodyA, bodyB, worldPoint, tangent_);
    normalMass_ = kn > 0 ? 1 / kn : 0; tangentMass_ = kt > 0 ? 1 / kt : 0;
    require_nonnegative(bodyA.friction, "Invalid friction"); require_nonnegative(bodyB.friction, "Invalid friction");
    require_nonnegative(bodyA.restitution, "Invalid restitution"); require_nonnegative(bodyB.restitution, "Invalid restitution");
    friction_ = std::sqrt(bodyA.friction) * std::sqrt(bodyB.friction);
    restitution_ = std::sqrt(std::min(bodyA.restitution, 1.0f) * std::min(bodyB.restitution, 1.0f));
    impactVelocity_ = normal.dot(bodyB.velocity_at(worldPoint) - bodyA.velocity_at(worldPoint));
    if (!s.warmStarting) normalImpulse = tangentImpulse = 0;
    tangentImpulse = std::clamp(tangentImpulse, -friction_ * normalImpulse, friction_ * normalImpulse);
    bias_ = 0; massScale_ = 1; impulseScale_ = 0;
    const float error = std::min(0.0f, s.linearSlop - penetration);
    if (s.mode == Stabilization::Baumgarte) bias_ = std::max(s.baumgarteFactor * error / dt, -s.contactSpeed);
    else if (s.mode == Stabilization::Soft) {
        const auto soft = softness(s.contactSoft, dt);
        bias_ = std::max(soft.massScale * soft.biasRate * error, -s.contactSpeed);
        massScale_ = soft.massScale; impulseScale_ = soft.impulseScale;
    }
}
void ContactConstraint::apply(Vect2 j) {
    bodyA.apply_impulse(-j, worldPoint); bodyB.apply_impulse(j, worldPoint);
}
void ContactConstraint::warm_start() {
    if (activeSettings_.warmStarting) apply(normal * normalImpulse + tangent_ * tangentImpulse);
}
void ContactConstraint::solve(float) {
    const float vn = normal.dot(bodyB.velocity_at(worldPoint) - bodyA.velocity_at(worldPoint));
    float delta = -normalMass_ * (massScale_ * vn + bias_) - impulseScale_ * normalImpulse;
    const float oldNormal = normalImpulse;
    normalImpulse = std::max(0.0f, oldNormal + delta);
    apply(normal * (normalImpulse - oldNormal));
    const float vt = tangent_.dot(bodyB.velocity_at(worldPoint) - bodyA.velocity_at(worldPoint));
    const float oldTangent = tangentImpulse, maximum = friction_ * normalImpulse;
    tangentImpulse = std::clamp(oldTangent - tangentMass_ * vt, -maximum, maximum);
    apply(tangent_ * (tangentImpulse - oldTangent));
}
void ContactConstraint::apply_restitution() {
    if (reused || restitution_ == 0 || impactVelocity_ >= -activeSettings_.restitutionThreshold) return;
    const float vn = normal.dot(bodyB.velocity_at(worldPoint) - bodyA.velocity_at(worldPoint));
    const float j = std::max(0.0f, -(vn + restitution_ * impactVelocity_) * normalMass_);
    // Bounce is a one-time impulse and is not carried into next step's warm start.
    apply(normal * j);
}
RevoluteConstraint::RevoluteConstraint(Body& a, Body& b, Vect2 p,
                                     std::optional<float> lower, std::optional<float> upper)
    : Constraint(a, b), localA(a.world_to_local(p)), localB(b.world_to_local(p)),
      lowerAngleLimit(lower), upperAngleLimit(upper) {
    require_finite(p);
    if ((lower && !std::isfinite(*lower)) || (upper && !std::isfinite(*upper)) ||
        (lower && upper && *lower > *upper)) throw std::invalid_argument("Invalid angle limits");
}
float RevoluteConstraint::get_rotation() const { return bodyB.theta - bodyA.theta; }
float RevoluteConstraint::motor_impulse() const { return motorImpulse_; }
void RevoluteConstraint::set_motor_speed(float speed, float maxTorque) {
    if (!std::isfinite(speed)) throw std::invalid_argument("Invalid motor speed");
    require_nonnegative(maxTorque, "Invalid motor torque");
    motorEnabled = true; motorSpeed = speed; maxMotorTorque = maxTorque;
    motorTargetAngle.reset(); motorImpulse_ = 0;
}
void RevoluteConstraint::set_motor_target_angle(float angle, float torque, float hertz, float damping, bool wrap) {
    if (!std::isfinite(angle)) throw std::invalid_argument("Invalid motor angle");
    require_nonnegative(torque, "Invalid motor torque"); require_nonnegative(hertz, "Invalid motor frequency");
    require_nonnegative(damping, "Invalid motor damping");
    if (wrap) angle = get_rotation() + std::remainder(angle - get_rotation(), 2 * pi);
    if (lowerAngleLimit) angle = std::max(angle, *lowerAngleLimit);
    if (upperAngleLimit) angle = std::min(angle, *upperAngleLimit);
    motorEnabled = true; motorTargetAngle = angle; maxMotorTorque = torque;
    motorHertz = hertz; motorDampingRatio = damping; motorImpulse_ = 0;
}
void RevoluteConstraint::disable_motor() { motorEnabled = false; motorImpulse_ = 0; }
void RevoluteConstraint::prepare(float dt, const SolverSettings& defaults) {
    activeSettings_ = settings.value_or(defaults); validate(activeSettings_);
    require_nonnegative(maxMotorTorque, "Invalid motor torque");
    require_nonnegative(motorHertz, "Invalid motor frequency");
    require_nonnegative(motorDampingRatio, "Invalid motor damping");
    if (!std::isfinite(motorSpeed) || (motorTargetAngle && !std::isfinite(*motorTargetAngle)) ||
        (lowerAngleLimit && !std::isfinite(*lowerAngleLimit)) ||
        (upperAngleLimit && !std::isfinite(*upperAngleLimit)) ||
        (lowerAngleLimit && upperAngleLimit && *lowerAngleLimit > *upperAngleLimit))
        throw std::invalid_argument("Invalid joint settings");
    worldA_ = bodyA.local_to_world(localA); worldB_ = bodyB.local_to_world(localB);
    rA_ = worldA_ - bodyA.pos; rB_ = worldB_ - bodyB.pos;
    const float m = bodyA.inverse_mass() + bodyB.inverse_mass();
    const float ia = bodyA.inverse_inertia(), ib = bodyB.inverse_inertia();
    k11_ = m + ia * rA_.y * rA_.y + ib * rB_.y * rB_.y;
    k12_ = -ia * rA_.x * rA_.y - ib * rB_.x * rB_.y;
    k22_ = m + ia * rA_.x * rA_.x + ib * rB_.x * rB_.x;
    pointBias_ = {}; massScale_ = 1; impulseScale_ = limitBiasRate_ = 0;
    if (activeSettings_.mode == Stabilization::Baumgarte) {
        limitBiasRate_ = activeSettings_.baumgarteFactor / dt;
    } else if (activeSettings_.mode == Stabilization::Soft) {
        const auto soft = softness(activeSettings_.jointSoft, dt);
        massScale_ = soft.massScale; impulseScale_ = soft.impulseScale; limitBiasRate_ = soft.biasRate;
    }
    pointBias_ = (worldB_ - worldA_) * limitBiasRate_;
    const float ratio = previousDt_ > 0 ? dt / previousDt_ : 1;
    pointImpulse_ = pointImpulse_ * ratio; lowerImpulse_ *= ratio; upperImpulse_ *= ratio; motorImpulse_ *= ratio;
    previousDt_ = dt;
    if (!activeSettings_.warmStarting) { pointImpulse_ = {}; lowerImpulse_ = upperImpulse_ = motorImpulse_ = 0; }
    if (!lowerAngleLimit) lowerImpulse_ = 0;
    if (!upperAngleLimit) upperImpulse_ = 0;
    if (!motorEnabled) motorImpulse_ = 0;
    motorImpulse_ = std::clamp(motorImpulse_, -maxMotorTorque * dt, maxMotorTorque * dt);
    motorGamma_ = motorBias_ = 0;
    if (motorEnabled && motorTargetAngle && motorHertz > 0 && ia + ib > 0) {
        const float effectiveI = 1 / (ia + ib);
        const float frequency = 2 * pi * std::min(motorHertz, 0.25f / dt);
        const float k = effectiveI * frequency * frequency;
        const float c = 2 * effectiveI * motorDampingRatio * frequency;
        motorGamma_ = 1 / (dt * (c + dt * k));
        motorBias_ = (get_rotation() - *motorTargetAngle) * dt * k * motorGamma_;
    }
}
void RevoluteConstraint::apply_point(Vect2 j) {
    bodyA.apply_impulse(-j, worldA_); bodyB.apply_impulse(j, worldB_);
}
void RevoluteConstraint::apply_angle(float j) {
    bodyA.apply_angular_impulse(-j); bodyB.apply_angular_impulse(j);
}
void RevoluteConstraint::warm_start() {
    if (!activeSettings_.warmStarting) return;
    apply_point(pointImpulse_); apply_angle(motorImpulse_ + lowerImpulse_ - upperImpulse_);
}
void RevoluteConstraint::solve_point() {
    const Vect2 velocity = bodyB.velocity_at(worldB_) - bodyA.velocity_at(worldA_);
    const Vect2 delta = solve_matrix(k11_, k12_, k22_, -(velocity + pointBias_)) * massScale_
                        - pointImpulse_ * impulseScale_;
    pointImpulse_ += delta; apply_point(delta);
}
void RevoluteConstraint::solve_motor(float dt) {
    const float inverseI = bodyA.inverse_inertia() + bodyB.inverse_inertia();
    if (!motorEnabled || inverseI <= 0) return;
    const float relative = (bodyB.is_static() ? 0 : bodyB.omega) - (bodyA.is_static() ? 0 : bodyA.omega);
    const float error = motorTargetAngle ? relative + motorBias_ + motorGamma_ * motorImpulse_ : relative - motorSpeed;
    const float delta = -error / (inverseI + motorGamma_);
    const float old = motorImpulse_, limit = maxMotorTorque * dt;
    motorImpulse_ = std::clamp(old + delta, -limit, limit);
    apply_angle(motorImpulse_ - old);
}
void RevoluteConstraint::solve_limits(float dt) {
    const float inverseI = bodyA.inverse_inertia() + bodyB.inverse_inertia();
    if (inverseI <= 0) return;
    const auto solveLimit = [&](float separation, float sign, float& accumulated) {
        const float relative = sign * ((bodyB.is_static() ? 0 : bodyB.omega) - (bodyA.is_static() ? 0 : bodyA.omega));
        const bool violated = separation < 0;
        const float scale = violated ? massScale_ : 1;
        const float feedback = violated ? impulseScale_ : 0;
        // Inside the range, prevent crossing the limit during the upcoming integration.
        const float bias = violated ? limitBiasRate_ * separation : separation / dt;
        const float delta = -scale * (relative + bias) / inverseI - feedback * accumulated;
        const float old = accumulated;
        accumulated = std::max(0.0f, old + delta);
        apply_angle(sign * (accumulated - old));
    };
    const float angle = get_rotation();
    if (lowerAngleLimit) solveLimit(angle - *lowerAngleLimit, 1, lowerImpulse_);
    if (upperAngleLimit) solveLimit(*upperAngleLimit - angle, -1, upperImpulse_);
}
void RevoluteConstraint::solve(float dt) { solve_point(); solve_motor(dt); solve_limits(dt); }

namespace {
// Area, first moment about Y, and polar area moment about the origin.
struct AreaMoments { double area = 0, firstX = 0, polar = 0; };
AreaMoments polygon_moments(const std::vector<Vect2>& vertices) {
    AreaMoments m;
    for (std::size_t i = 0; i < vertices.size(); ++i) {
        const auto a = vertices[i], b = vertices[(i + 1) % vertices.size()];
        const double cross = double(a.x) * b.y - double(a.y) * b.x;
        m.area += cross / 2;
        m.firstX += (double(a.x) + b.x) * cross / 6;
        m.polar += cross * (double(a.x) * a.x + double(a.x) * b.x + double(b.x) * b.x
                         + double(a.y) * a.y + double(a.y) * b.y + double(b.y) * b.y) / 12;
    }
    return m;
}
AreaMoments circle_segment_moments(double center, double radius, double lo, double hi) {
    // Integrate vertical strips of a circle, x = center + radius*u.
    const auto primitives = [](double u) {
        const double root = std::sqrt(std::max(0.0, 1 - u * u)), angle = std::asin(u);
        return std::array<double, 4>{(u * root + angle) / 2, -root * root * root / 3,
            (angle - u * root * (1 - 2 * u * u)) / 8,
            (3 * angle + u * root * (5 - 2 * u * u)) / 8};
    };
    auto f = primitives(hi); const auto l = primitives(lo);
    for (std::size_t i = 0; i < f.size(); ++i) f[i] -= l[i];
    const double rr = radius * radius;
    return {2 * rr * f[0], 2 * rr * (center * f[0] + radius * f[1]),
        2 * rr * (center * center * f[0] + 2 * center * radius * f[1] + rr * f[2])
            + (2.0 / 3.0) * rr * rr * f[3]};
}
} // namespace

World::World(Vect2 g) : gravity(g) { require_finite(g); }
Body& World::add_body(Vect2 position, std::vector<Shape> shapes, float mass, float inertia, bool fixed) {
    auto body = std::make_unique<Body>(position, std::move(shapes), mass, inertia, fixed);
    body->id_ = nextId_++;
    bodies_.push_back(std::move(body));
    return *bodies_.back();
}
Body& World::add_box(float x, float y, float w, float h, float density, bool fixed) {
    require_positive(w, "Box width must be positive"); require_positive(h, "Box height must be positive");
    require_positive(density, "Density must be positive");
    const float mass = density * w * h;
    std::vector<Vect2> vertices{{-w/2, -h/2}, {w/2, -h/2}, {w/2, h/2}, {-w/2, h/2}};
    return add_body({x, y}, {ConvexPolygonShape{std::move(vertices)}}, mass, mass * (w*w + h*h) / 12, fixed);
}
Body& World::add_circle(float x, float y, float radius, float density, bool fixed) {
    require_positive(radius, "Circle radius must be positive"); require_positive(density, "Density must be positive");
    const float mass = density * pi * radius * radius;
    return add_body({x, y}, {CircleShape{radius}}, mass, mass * radius * radius / 2, fixed);
}
Body& World::add_capsule(float x, float y, float length, float r1, float r2, float density, bool fixed) {
    require_nonnegative(length, "Capsule length must be nonnegative");
    require_positive(r1, "Capsule radius must be positive"); require_positive(r2, "Capsule radius must be positive");
    require_positive(density, "Density must be positive");
    // If one endpoint disk contains the other, the convex hull is just the larger disk.
    if (length <= std::abs(r2 - r1)) return add_circle(x, y, std::max(r1, r2), density, fixed);
    const double k = (double(r1) - r2) / length;
    const double s = std::sqrt(1 - k * k), c1 = -double(length) / 2, c2 = double(length) / 2;
    std::vector<Vect2> vertices{
        {float(c1 + r1*k), float(-r1*s)}, {float(c2 + r2*k), float(-r2*s)},
        {float(c2 + r2*k), float(r2*s)}, {float(c1 + r1*k), float(r1*s)}};
    const auto rectangle = polygon_moments(vertices);
    const auto left = circle_segment_moments(c1, r1, -1, k);
    const auto right = circle_segment_moments(c2, r2, k, 1);
    const double area = rectangle.area + left.area + right.area;
    const double centroid = (rectangle.firstX + left.firstX + right.firstX) / area;
    const double polar = rectangle.polar + left.polar + right.polar - area * centroid * centroid;
    // Collision geometry overlaps, but the integration above partitions the hull without overlap.
    for (auto& v : vertices) v.x -= float(centroid);
    std::vector<Shape> shapes{ConvexPolygonShape{std::move(vertices)},
        CircleShape{r1, {float(c1 - centroid), 0}}, CircleShape{r2, {float(c2 - centroid), 0}}};
    return add_body({x, y}, std::move(shapes), float(density * area), float(density * polar), fixed);
}
RevoluteConstraint& World::add_revolute_constraint(Body& a, Body& b, Vect2 anchor,
                                                  std::optional<float> lower, std::optional<float> upper) {
    const auto owns = [&](const Body& body) {
        return std::any_of(bodies_.begin(), bodies_.end(), [&](const auto& p) { return p.get() == &body; });
    };
    if (!owns(a) || !owns(b)) throw std::invalid_argument("Joint bodies must belong to this world");
    if (a.is_static() && b.is_static()) throw std::invalid_argument("Joint needs a dynamic body");
    joints_.push_back(std::make_unique<RevoluteConstraint>(a, b, anchor, lower, upper));
    return *joints_.back();
}
bool World::remove_body(std::uint64_t id) {
    const auto it = std::find_if(bodies_.begin(), bodies_.end(), [&](const auto& b) { return b->id() == id; });
    if (it == bodies_.end()) return false;
    contacts_.clear();
    std::erase_if(joints_, [&](const auto& j) { return j->bodyA.id() == id || j->bodyB.id() == id; });
    bodies_.erase(it);
    return true;
}
void World::clear() {
    contacts_.clear(); joints_.clear(); bodies_.clear();
    accumulator_ = 0; previousDt_ = 0; before_step = {};
}
const std::vector<std::unique_ptr<Body>>& World::bodies() const { return bodies_; }
const std::vector<std::unique_ptr<RevoluteConstraint>>& World::joints() const { return joints_; }
const std::vector<ContactConstraint>& World::contacts() const { return contacts_; }
void World::detect_collisions() {
    std::unordered_map<ContactKey, const ContactConstraint*, ContactKeyHash> old;
    for (const auto& c : contacts_) old.emplace(c.key, &c);
    std::vector<ContactConstraint> contacts;
    for (const auto& m : CollisionHelper::handle_collisions(bodies_)) {
        for (const auto& p : m.points) {
            ContactKey key{m.bodyA->id(), m.bodyB->id(), m.shapeA, m.shapeB, p.feature};
            contacts.emplace_back(*m.bodyA, *m.bodyB, key, p.point, m.normal, p.penetration);
            auto& c = contacts.back();
            if (const auto it = old.find(key); it != old.end() && it->second->normal.dot(c.normal) > 0.95f) {
                c.reused = true; c.normalImpulse = it->second->normalImpulse;
                c.tangentImpulse = it->second->tangentImpulse; c.settings = it->second->settings;
                old.erase(it);
            }
        }
    }
    contacts_.swap(contacts);
}
void World::solve_constraints(float dt) {
    // Capture every contact's pre-impact velocity before any joint/contact warm starting.
    for (auto& c : contacts_) c.prepare(dt, settings);
    for (auto& j : joints_) j->prepare(dt, settings);
    for (auto& j : joints_) j->warm_start();
    for (auto& c : contacts_) c.warm_start();
    for (int i = 0; i < settings.iterations; ++i) {
        for (auto& j : joints_) j->solve(dt);
        for (auto& c : contacts_) c.solve(dt);
    }
    for (auto& c : contacts_) c.apply_restitution();
}
void World::step_fixed(float dt) {
    require_positive(dt, "Time step must be positive"); validate(settings); require_finite(gravity);
    if (before_step) before_step(*this, dt);
    for (auto& b : bodies_) b->integrate_velocity(gravity, dt);
    detect_collisions();
    if (previousDt_ > 0 && dt != previousDt_) {
        const float ratio = dt / previousDt_;
        for (auto& c : contacts_) { c.normalImpulse *= ratio; c.tangentImpulse *= ratio; }
    }
    solve_constraints(dt);
    for (auto& b : bodies_) { b->integrate_position(dt); b->clear_forces(); }
    previousDt_ = dt;
}
int World::step(double elapsed, double fixedDt, int maxSteps) {
    if (!std::isfinite(elapsed) || elapsed < 0 || !std::isfinite(fixedDt) || fixedDt <= 0 ||
        !std::isfinite(float(fixedDt)) || float(fixedDt) <= 0 || maxSteps < 1)
        throw std::invalid_argument("Invalid simulation timing");
    accumulator_ = std::min(accumulator_ + elapsed, fixedDt * maxSteps);
    int steps = 0;
    while (steps < maxSteps && accumulator_ + fixedDt * 1e-9 >= fixedDt) {
        step_fixed(float(fixedDt));
        accumulator_ = std::max(0.0, accumulator_ - fixedDt); ++steps;
    }
    return steps;
}
void World::update_state(float elapsed) { step(elapsed); }
