#ifndef HOLOHOVER_SIMULATOR_COLLISIONS_HPP
#define HOLOHOVER_SIMULATOR_COLLISIONS_HPP

// Contacts of the puck with the walls and the hovercraft.
//
// Model of each contact, node parameters wall_collision_model and hovercraft_collision_model (config/*.yaml):
//   box2d:                Box2D's own contact solver with the fixture values
//   elastic:              v_n' = -e v_n, tangential velocity and spin unchanged
//   walton:               Walton impact (normal restitution e_n, Coulomb friction mu,
//                         tangential restitution e_t), the model fitted by identification/ (see model.py there)
//
// Walton at a wall: solved in the frame of the wall (walton_impact, bounce_puck).
// Walton at the hovercraft: the two-body law (walton_two_body), both bodies recoil and spin, with their Box2D masses
// and inertias. It is the law fitted on the puck-hovercraft hits (identification/robot_hits.py impact()), so its
// e_n, mu, e_t are the identified ones as they are.

#include <box2d/box2d.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

enum class CollisionModel { box2d, elastic, walton };

struct CollisionParams {
    CollisionModel model = CollisionModel::elastic;
    double restitution = 0.9;                // elastic
    double e_n = 0.85, mu = 0.2, e_t = 0.3;  // walton
};

inline CollisionModel parse_collision_model(const std::string &model)
{
    if (model == "box2d") return CollisionModel::box2d;
    if (model == "elastic") return CollisionModel::elastic;
    if (model == "walton") return CollisionModel::walton;
    throw std::invalid_argument("collision model must be box2d, elastic or walton, not '" + model + "'");
}

// Parameters <contact>_collision_model, elastic.<contact>.restitution, walton.<contact>.{e_n,mu,e_t}
inline CollisionParams load_collision_params(rclcpp::Node &node, const std::string &contact,
                                             const std::string &default_model, double default_restitution)
{
    CollisionParams c;
    const auto model = node.declare_parameter<std::string>(contact + "_collision_model", default_model);
    c.model = parse_collision_model(model);
    c.restitution = node.declare_parameter<double>("elastic." + contact + ".restitution", default_restitution);
    c.e_n = node.declare_parameter<double>("walton." + contact + ".e_n", c.e_n);
    c.mu = node.declare_parameter<double>("walton." + contact + ".mu", c.mu);
    c.e_t = node.declare_parameter<double>("walton." + contact + ".e_t", c.e_t);
    RCLCPP_INFO(node.get_logger(), "Puck-%s collision model: %s", contact.c_str(), model.c_str());
    return c;
}

// Velocity v and spin w of the puck after an impact, v relative to the surface that is hit. n: surface normal
// towards the puck, r: puck radius, kappa = I / (m r^2). Same law as impact() in identification/model.py
inline void walton_impact(b2Vec2 &v, float &w, b2Vec2 n, float r, float kappa, const CollisionParams &c)
{
    const b2Vec2 t(-n.y, n.x);  // z x n
    const float vn = b2Dot(v, n), vt = b2Dot(v, t);
    if (vn >= 0) return;

    // slip of the contact point: (u_t)
    const float slip = vt - r * w;  

    // Largest change of slip Coulomb friction can produce: mu * P_n / m_t  [m/s]
    const float coulomb_slip_limit = float(c.mu * (1 + c.e_n) * -vn * (1 + kappa) / kappa);
    // Stick: friction stops the slip completely (|slip|). Slide: friction runs out first.
    const float slip_reduction = std::min(std::abs(slip), coulomb_slip_limit);

    // if (1 + c.e_t) * abs(slip) <= coulomb_slip_limit
    //      STICK: friction is strong enough to stop the slip completely
    // else
    //      SLIDE: friction runs out first, so it removes only what it can

    // Change of slip over the impact: Delta U_t = P_t / m_t  [m/s]
    const float du = -std::copysign(1.0f, slip) * float(1 + c.e_t) * slip_reduction;

    v = float(-c.e_n * vn) * n + (vt + kappa / (1 + kappa) * du) * t; // v_t' = v_t + P_t/m 
    w -= du / (r * (1 + kappa));                                      // w' = w - R*P_t/I
}

// Bounce of the puck on a surface with normal n (towards the puck) whose contact point moves with surface_v.
// Returns the impulse given to the puck (zero when it is not moving into the surface)
inline b2Vec2 bounce_puck(b2Body *puck, b2Vec2 n, b2Vec2 surface_v, const CollisionParams &c)
{
    const b2Vec2 v0 = puck->GetLinearVelocity();
    b2Vec2 v = v0 - surface_v;  // in the frame of the surface
    const float vn = b2Dot(v, n);
    if (vn >= 0) return b2Vec2_zero;
    float w = puck->GetAngularVelocity();
    if (c.model == CollisionModel::elastic) {
        v -= float(1 + c.restitution) * vn * n;
    } else {
        const float r = puck->GetFixtureList()->GetShape()->m_radius;
        walton_impact(v, w, n, r, puck->GetInertia() / (puck->GetMass() * r * r), c);
    }
    puck->SetLinearVelocity(v + surface_v);
    puck->SetAngularVelocity(w);
    return puck->GetMass() * (v + surface_v - v0);
}

// Walton impact between the puck and a second dynamic body (the hovercraft) touching at `point`, n: unit normal
// from the other body to the puck. Same law as robot_hits.py impact():
//   u = relative velocity of the two contact points, u_n = u.n < 0 (approaching), u_t = u.t (slip)
//   P_n = -(1 + e_n) M_n u_n,   P_t = -sign(u_t) (1 + e_t) min(M_t |u_t|, mu P_n)
//   1/M_k = 1/m_p + 1/m_o + (r_p x k)^2 / I_p + (r_o x k)^2 / I_o   (k = n, t; r: centre -> contact point)
// The impulse P_n n + P_t t goes to the puck, its opposite to the other body, both at `point`.
inline void walton_two_body(b2Body *puck, b2Body *other, b2Vec2 n, b2Vec2 point, const CollisionParams &c)
{
    const b2Vec2 t(-n.y, n.x);
    const b2Vec2 rp = point - puck->GetWorldCenter(), ro = point - other->GetWorldCenter();
    const b2Vec2 u = puck->GetLinearVelocityFromWorldPoint(point) - other->GetLinearVelocityFromWorldPoint(point);
    const float un = b2Dot(u, n), ut = b2Dot(u, t);
    if (un >= 0) return;
    const float mp = puck->GetMass(), mo = other->GetMass();
    const float Ip = puck->GetInertia() - mp * puck->GetLocalCenter().LengthSquared();   // about the centre of mass
    const float Io = other->GetInertia() - mo * other->GetLocalCenter().LengthSquared();
    const auto inv_m = [&](b2Vec2 k) {
        const float cp = b2Cross(rp, k), co = b2Cross(ro, k);
        return 1 / mp + 1 / mo + cp * cp / Ip + co * co / Io;
    };
    const float Pn = float(-(1 + c.e_n)) * un / inv_m(n);
    const float Pt = -std::copysign(1.0f, ut) * float(1 + c.e_t) * std::min(std::abs(ut) / inv_m(t), float(c.mu) * Pn);
    const b2Vec2 P = Pn * n + Pt * t;
    puck->ApplyLinearImpulse(P, point, true);
    other->ApplyLinearImpulse(-P, point, true);
}

// The real puck: weighed 2026-12-01. Its restitution in the box2d model (the hovercraft-puck contact, whose fixture
// has 0: Box2D takes the larger) gives the impact gain kappa = (1 + e) m_R / (m_R + m_p) = 1.384 fitted on the real
// shots (2026-11-30) with the 146.3 g hovercraft, the planner's (shot_planner_config.yaml: 25 g, e 0.62).
// Before 2026-12-02: density 1 kg/m^2 (3.85 g) and restitution 0.8, kappa 1.75.
constexpr float PUCK_MASS = 0.0238f;        // kg
constexpr float PUCK_RESTITUTION = 0.61f;
// Linear damping (Box2D: v /= 1 + h c per step, ~ exp(-c t)): the real puck's viscous friction, fitted 2026-12-02 on
// 309 free glides of 11 real bags, 0.024 +- 0.003 1/s (shot_planner_config.yaml puck.friction). Was 0.4.
constexpr float PUCK_LINEAR_DAMPING = 0.024f;

// Puck body of the simulator (fixture values of the box2d model), at rest at `position`
inline b2Body *create_puck(b2World &world, b2Vec2 position, float radius,
                           float linear_damping = PUCK_LINEAR_DAMPING, float angular_damping = 0.5f)
{
    b2BodyDef def;
    def.type = b2_dynamicBody;
    def.linearDamping = linear_damping;
    def.angularDamping = angular_damping;
    def.position = position;
    b2Body *puck = world.CreateBody(&def);
    b2CircleShape shape;
    shape.m_radius = radius;
    b2FixtureDef fixture;
    fixture.shape = &shape;
    fixture.density = PUCK_MASS / (b2_pi * radius * radius);
    fixture.friction = 0.02f;
    fixture.restitution = PUCK_RESTITUTION;
    // Restitution at every impact speed. Box2D's default restitutionThreshold (1 m/s, its guard against jitter in
    // resting contacts) made the hovercraft-puck contacts under 1 m/s fully inelastic (e = 0). A contact takes the
    // smaller threshold of its two fixtures, so this one covers them all.
    fixture.restitutionThreshold = 0.0f;
    puck->CreateFixture(&fixture);
    puck->GetUserData().pointer = reinterpret_cast<uintptr_t>("puck");
    return puck;
}

// Static wall of the given shape (fixture values of the box2d model)
inline b2Body *create_wall(b2World &world, const b2Shape &shape, b2Vec2 position = b2Vec2_zero)
{
    b2BodyDef def;
    def.type = b2_staticBody;
    def.position = position;
    b2Body *wall = world.CreateBody(&def);
    b2FixtureDef fixture;
    fixture.shape = &shape;
    fixture.restitution = 0.0f;
    fixture.friction = 0.05f;
    wall->CreateFixture(&fixture);
    wall->GetUserData().pointer = reinterpret_cast<uintptr_t>("wall");
    return wall;
}

// Update Sep 30: collision detector
// node: for the wall_collided / hovercraft_collided topics and the logs, nullptr for none (collision_replay)
class ContactListener : public b2ContactListener {
public:
    ContactListener(rclcpp::Node *node, CollisionParams wall, CollisionParams hovercraft)
        : node_(node), wall_(wall), hovercraft_(hovercraft)
    {
        if (!node_) return;
        wall_collided_pub_ = node_->create_publisher<std_msgs::msg::Bool>("wall_collided", 10);
        hovercraft_collided_pub_ = node_->create_publisher<std_msgs::msg::Bool>("hovercraft_collided", 10);
    }

    // elastic / walton: the bounce is set in BeginContact, Box2D only keeps the bodies apart
    void PreSolve(b2Contact *contact, const b2Manifold *) override {
        const Puck p(contact);
        if (p.params(*this) && p.params(*this)->model != CollisionModel::box2d) {
            contact->SetRestitution(0.0f);
            contact->SetFriction(0.0f);
        }
    }

    void BeginContact(b2Contact *contact) override {
        const Puck p(contact);
        if (!p.puck) return;
        const CollisionParams *c = p.params(*this);
        if (!c) {
            if (node_) RCLCPP_WARN(node_->get_logger(), "Puck collided with an unknown object.");
            return;
        }
        if (node_) RCLCPP_INFO(node_->get_logger(), "Puck collided with %s.", p.wall ? "wall" : "hovercraft");
        publish(p, true);
        if (c->model == CollisionModel::box2d) return;

        b2WorldManifold m;
        contact->GetWorldManifold(&m);
        const b2Vec2 n = p.puck_is_a ? -m.normal : m.normal;  // the manifold normal points from A to B
        const b2Vec2 point = m.points[0];
        b2Body *other = p.other->GetBody();
        if (p.hovercraft && c->model == CollisionModel::walton)
            walton_two_body(p.puck->GetBody(), other, n, point, *c);
        else {
            const b2Vec2 impulse = bounce_puck(p.puck->GetBody(), n, other->GetLinearVelocityFromWorldPoint(point), *c);
            if (p.hovercraft)
                other->ApplyLinearImpulse(-impulse, point, true);
        }
    }

    void EndContact(b2Contact *contact) override {
        const Puck p(contact);
        if (!p.puck) return;
        if (!p.params(*this)) {
            if (node_) RCLCPP_WARN(node_->get_logger(), "Puck stopped colliding with an unknown object.");
            return;
        }
        if (node_) RCLCPP_INFO(node_->get_logger(), "Puck stopped colliding with %s.", p.wall ? "wall" : "hovercraft");
        publish(p, false);
    }

private:
    static bool is(b2Fixture *f, const char *name) {
        const char *data = reinterpret_cast<const char *>(f->GetBody()->GetUserData().pointer);
        return data && std::string(data) == name;
    }

    // The puck and the other fixture of a contact (puck null when the puck is not in it)
    struct Puck {
        b2Fixture *puck = nullptr, *other = nullptr;
        bool puck_is_a = false, wall = false, hovercraft = false;
        explicit Puck(b2Contact *contact) {
            b2Fixture *a = contact->GetFixtureA(), *b = contact->GetFixtureB();
            if (is(a, "puck")) { puck = a; other = b; puck_is_a = true; }
            else if (is(b, "puck")) { puck = b; other = a; }
            else return;
            wall = is(other, "wall");
            hovercraft = is(other, "hovercraft");
        }
        const CollisionParams *params(const ContactListener &l) const {
            return wall ? &l.wall_ : hovercraft ? &l.hovercraft_ : nullptr;
        }
    };

    void publish(const Puck &p, bool collided) {
        if (!node_) return;
        std_msgs::msg::Bool msg;
        msg.data = collided;
        (p.wall ? wall_collided_pub_ : hovercraft_collided_pub_)->publish(msg);
    }

    rclcpp::Node *node_;
    CollisionParams wall_, hovercraft_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr wall_collided_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr hovercraft_collided_pub_;
};

#endif // HOLOHOVER_SIMULATOR_COLLISIONS_HPP
