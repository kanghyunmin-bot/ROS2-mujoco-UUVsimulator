// Stonefish 1.5 free rigid-body replay. All loads are prescribed in world axes.
#include <core/ConsoleSimulationApp.h>
#include <core/SimulationManager.h>
#include <entities/solids/Sphere.h>
#include <actuators/Actuator.h>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>

using Row = std::array<double, 6>;

struct Inputs {
    int count = 0;
    double dt = 0., mass = 0., ix = 0., iy = 0., iz = 0.;
    std::vector<Row> loads;
};

// A pre-step call on the body would be erased by the simulation callback.
// Stonefish clears forces first, then invokes registered actuators once.
class Replay final : public sf::Actuator {
public:
    Replay(sf::SolidEntity* hull, const Inputs& data)
        : sf::Actuator("Prescribed load"), hull_(hull), data_(data) {}
    sf::ActuatorType getType() const override { return sf::ActuatorType::PUSH; }
    void Update(sf::Scalar dt) override {
        if (std::abs(dt - data_.dt) > 1e-10)
            throw std::runtime_error("Unexpected integration dt");
        const Row& r = data_.loads.at(index++);
        hull_->ApplyCentralForce(sf::Vector3(r[0], r[1], r[2]));
        hull_->ApplyTorque(sf::Vector3(r[3], r[4], r[5]));
    }
    size_t index = 0;
private:
    sf::SolidEntity* hull_;
    const Inputs& data_;
};

class Manager final : public sf::SimulationManager {
public:
    explicit Manager(const Inputs& data) : sf::SimulationManager(1. / data.dt), input(data) {}
    void BuildScenario() override {
        setGravity(0.);
        CreateMaterial("Proxy", 1000., .2);
        sf::BodyPhysicsSettings settings;
        settings.mode = sf::BodyPhysicsMode::SURFACE;
        settings.buoyancy = false;
        body = new sf::Sphere("ProxyBody", settings, .1, sf::I4(), "Proxy", "");
        body->SetArbitraryPhysicalProperties(input.mass, sf::Vector3(input.ix, input.iy, input.iz), sf::I4());
        AddSolidEntity(body, sf::I4());
        body->getRigidBody()->setDamping(0., 0.);
        actuator = new Replay(body, input);
        AddActuator(actuator);
    }
    sf::Sphere* body = nullptr;
    Replay* actuator = nullptr;
    const Inputs& input;
};

class Application final : public sf::ConsoleSimulationApp {
public:
    Application(Manager* m, std::ofstream& output)
        : sf::ConsoleSimulationApp("Wrench replay", "./", m), manager(m), stream(output) {}
protected:
    void LoopInternal() override {
        std::vector<std::array<double, 14>> states(manager->input.count);
        const auto start = std::chrono::steady_clock::now();
        for (auto& row : states) {
            StepSimulation();
            const auto pose = manager->body->getRigidBody()->getWorldTransform();
            const auto p = pose.getOrigin();
            const auto q = pose.getRotation();
            const auto v = manager->body->getLinearVelocity();
            const auto w = manager->body->getAngularVelocity();
            row = {manager->getSimulationTime(), p.x(), p.y(), p.z(), q.x(), q.y(), q.z(), q.w(),
                   v.x(), v.y(), v.z(), w.x(), w.y(), w.z()};
        }
        const std::chrono::duration<double> wall = std::chrono::steady_clock::now() - start;
        if (manager->actuator->index != states.size()) throw std::runtime_error("Unexpected update count");
        std::cout << "Stonefish " << states.size() << " steps in " << wall.count() << " s\n";
        stream << std::setprecision(17);
        for (const auto& row : states) {
            for (double x : row) stream << x << " ";
            stream << "\n";
        }
        stream.flush();
        StopSimulation();
        Quit();
    }
private:
    Manager* manager;
    std::ofstream& stream;
};

int main(int argc, char** argv) {
    if (argc != 3 || std::filesystem::exists(argv[2])) return 2;
    Inputs data;
    std::ifstream in(argv[1]);
    if (!(in >> data.count >> data.dt >> data.mass >> data.ix >> data.iy >> data.iz)
        || data.count < 1 || data.count > 100000 || data.dt <= 0.) return 3;
    data.loads.resize(data.count);
    for (auto& row : data.loads) {
        for (double& x : row) if (!(in >> x) || !std::isfinite(x)) return 4;
    }
    std::ofstream out(argv[2]);
    if (!out) return 5;
    Application app(new Manager(data), out);
    app.Run(true, false, data.dt);
    return out ? 0 : 6;
}
