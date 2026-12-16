// Stonefish 1.5 body-state feedback with the common submerged load model.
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
#include <cstdlib>
#include <ctime>
#include <sys/resource.h>
#include <unistd.h>

static long long nanos(clockid_t clock) {
    timespec value{};
    if (clock_gettime(clock, &value)) throw std::runtime_error("Failed to read process clock");
    return value.tv_sec * 1000000000LL + value.tv_nsec;
}

static const auto entry = nanos(CLOCK_MONOTONIC);
static std::filesystem::path timingFile;

using Row = std::array<double, 6>;

struct Inputs {
    int count = 0;
    double dt = 0., mass = 0., ix = 0., iy = 0., iz = 0.;
    std::array<double,3> current{}, lever{};
    Row linear{}, quadratic{};
    double lift = 0., weight = 0.;
    std::vector<Row> loads;
};

// A pre-step call on the body would be erased by the simulation callback.
// Stonefish clears forces first, then invokes registered actuators once.
class Replay final : public sf::Actuator {
public:
    Replay(sf::SolidEntity* hull, const Inputs& data)
        : sf::Actuator("Common underwater load"), hull_(hull), data_(data) {}
    sf::ActuatorType getType() const override { return sf::ActuatorType::PUSH; }
    void Update(sf::Scalar dt) override {
        if (std::abs(dt - data_.dt) > 1e-10)
            throw std::runtime_error("Unexpected integration dt");
        const Row& motor = data_.loads.at(index++);
        const auto basis = hull_->getRigidBody()->getWorldTransform().getBasis();
        const sf::Vector3 current(data_.current[0],data_.current[1],data_.current[2]);
        const sf::Vector3 rel = basis.transpose() * (hull_->getLinearVelocity() - current);
        const sf::Vector3 ang = basis.transpose() * hull_->getAngularVelocity();
        const Row vel{rel.x(),rel.y(),rel.z(),ang.x(),ang.y(),ang.z()};
        Row total;
        for (size_t i = 0; i < 6; ++i)
            total[i] = motor[i] - (data_.linear[i] + data_.quadratic[i] * std::abs(vel[i])) * vel[i];
        const sf::Vector3 buoyancy(0., 0., data_.lift);
        const sf::Vector3 lever(data_.lever[0],data_.lever[1],data_.lever[2]);
        hull_->ApplyCentralForce(basis * sf::Vector3(total[0],total[1],total[2]) +
                                 sf::Vector3(0.,0.,data_.lift-data_.weight));
        hull_->ApplyTorque(basis * sf::Vector3(total[3],total[4],total[5]) + (basis * lever).cross(buoyancy));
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
        std::vector<std::array<long long, 2>> samples;
        auto sample = [&]() {
            if (!timingFile.empty())
                samples.push_back({nanos(CLOCK_MONOTONIC), nanos(CLOCK_PROCESS_CPUTIME_ID)});
        };
        if (!timingFile.empty()) samples.reserve(states.size()+1);
        sample();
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
            sample();
        }
        const std::chrono::duration<double> wall = std::chrono::steady_clock::now() - start;
        if (manager->actuator->index != states.size()) throw std::runtime_error("Unexpected update count");
        std::cout << "Stonefish " << states.size() << " steps in " << wall.count() << " s\n";
        if (!timingFile.empty()) {
            rusage stats{};
            if (getrusage(RUSAGE_SELF, &stats)) throw std::runtime_error("Missing process RSS");
            std::ofstream trace(timingFile);
            trace << entry << "," << stats.ru_maxrss << "," << getpid() << std::endl;
            for (const auto& t : samples) trace << t[0] << "," << t[1] << "\n";
            if (!trace) throw std::runtime_error("Could not write timing trace");
        }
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
    const char* enabled = std::getenv("UUV_FEEDBACK_TIMING");
    if (enabled && std::string(enabled) == "1") {
        timingFile = std::filesystem::path(argv[2]).replace_extension(".timing.csv");
        if (std::filesystem::exists(timingFile)) return 2;
    }
    Inputs data;
    std::ifstream in(argv[1]);
    if (!(in >> data.count >> data.dt >> data.mass >> data.ix >> data.iy >> data.iz)
        || data.count < 1 || data.count > 100000 || data.dt <= 0.) return 3;
    for (double& x : data.current) if (!(in >> x) || !std::isfinite(x)) return 4;
    for (double& x : data.linear) if (!(in >> x) || !std::isfinite(x) || x < 0.) return 4;
    for (double& x : data.quadratic) if (!(in >> x) || !std::isfinite(x) || x < 0.) return 4;
    for (double& x : data.lever) if (!(in >> x) || !std::isfinite(x)) return 4;
    if (!(in >> data.lift >> data.weight) || !std::isfinite(data.lift) || !std::isfinite(data.weight)) return 4;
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
