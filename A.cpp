#include <iostream>
#include <string>
#include <iomanip>
#include <exception>

using namespace std;

class SignalJammingException : public exception {
private:
    string alertMessage;

public:
    SignalJammingException(string msg) : alertMessage(msg) {}

    const char* what() const noexcept override {
        return alertMessage.c_str();
    }
};

template <typename T>
class FlightPathBuffer {
private:
    T waypoints[3];
    int count;

public:
    FlightPathBuffer() : count(0) {}

    void addWaypoint(T coord) {
        if (count < 3) {
            waypoints[count++] = coord;
        }
    }

    T getTotalDistance() const {
        T total = 0;
        for (int i = 0; i < count; i++) {
            total += waypoints[i];
        }
        return total;
    }
};

class MobileHiveTruck {
private:
    string convoyID;
    double meshBandwidthMbps;

public:
    MobileHiveTruck(string id, double bandwidth)
        : convoyID(id), meshBandwidthMbps(bandwidth) {}

    void verifyHiveUplink() const {
        cout << "Synced with Mobile Hive [" << convoyID << "] (Mesh Bandwidth: "
             << fixed << setprecision(1) << meshBandwidthMbps << " Mbps)." << endl;
    }
};

class LidarObstacleGimbal {
private:
    double scanRefreshHz;

public:
    LidarObstacleGimbal(double hz) : scanRefreshHz(hz) {}

    void verifyCollisionAvoidance() const {
        if (scanRefreshHz < 30.0) {
            throw SignalJammingException("NAV FAULT: Solid-state LiDAR refresh fell below 30 Hz safety floor.");
        }
        cout << "360-degree LiDAR gimbal scanning at " << fixed << setprecision(0)
             << scanRefreshHz << " Hz." << endl;
    }
};

class SwarmAgent {
protected:
    string callsign;
    string frequencyBand;
    bool autonomousMode;

public:
    static int airborneUnits;

    SwarmAgent(string id, string band)
        : callsign(id), frequencyBand(band), autonomousMode(true) {
        airborneUnits++;
    }

    virtual ~SwarmAgent() {
        airborneUnits--;
    }

    virtual void executeSortie() = 0;

    bool operator==(const SwarmAgent& other) const {
        return this->frequencyBand == other.frequencyBand;
    }

    friend class SwarmMarshal;

    friend ostream& operator<<(ostream& out, const SwarmAgent& agent) {
        out << "[Drone: " << agent.callsign << " | Band: " << agent.frequencyBand
            << " | AI: " << (agent.autonomousMode ? "AUTONOMOUS" : "MANUAL-RTH") << "]";
        return out;
    }
};

int SwarmAgent::airborneUnits = 0;

class ThermalMapperModule : virtual public SwarmAgent {
protected:
    double coverageSqKm;

public:
    ThermalMapperModule(string id, string band, double area)
        : SwarmAgent(id, band), coverageSqKm(area) {}

    void scanTerrainGrid() {
        cout << "Multispectral thermal sweep [" << callsign << "] mapped "
             << fixed << setprecision(2) << coverageSqKm << " sq km." << endl;
    }
};

class MeshRelayModule : virtual public SwarmAgent {
protected:
    double packetLossPct;

public:
    MeshRelayModule(string id, string band, double loss)
        : SwarmAgent(id, band), packetLossPct(loss) {}

    void checkSwarmLink() {
        if (packetLossPct > 12.0) {
            throw SignalJammingException("RF INTERFERENCE: Mesh packet loss exceeded 12.0% threshold.");
        }
        cout << "Peer-to-peer mesh relay [" << callsign << "] packet loss nominal at "
             << fixed << setprecision(1) << packetLossPct << "%." << endl;
    }
};

class ReconQuadcopter : public ThermalMapperModule, public MeshRelayModule {
private:
    LidarObstacleGimbal lidar;
    MobileHiveTruck* homeHive;
    FlightPathBuffer<double> sectorLegsKm;
    int batteryPercent;

public:
    ReconQuadcopter(string id, string band, double area, double loss, double lidarHz, MobileHiveTruck* hive, int battery)
        : SwarmAgent(id, band),
          ThermalMapperModule(id, band, area),
          MeshRelayModule(id, band, loss),
          lidar(lidarHz),
          homeHive(hive),
          batteryPercent(battery) {
        sectorLegsKm.addWaypoint(4.2);
        sectorLegsKm.addWaypoint(6.8);
        sectorLegsKm.addWaypoint(5.5);
    }

    ~ReconQuadcopter() {
        cout << "Drone " << callsign << " landed on charging pad and rotors locked." << endl;
    }

    ReconQuadcopter& operator+=(int chargeBoost) {
        batteryPercent += chargeBoost;
        if (batteryPercent > 100) {
            batteryPercent = 100;
        }
        return *this;
    }

    void executeSortie() override {
        cout << "\n--- Swarm Drone Sortie Telemetry: " << *this << " ---" << endl;
        if (homeHive != nullptr) {
            homeHive->verifyHiveUplink();
        }
        lidar.verifyCollisionAvoidance();
        scanTerrainGrid();
        checkSwarmLink();
        cout << "Total Sortie Route: " << fixed << setprecision(1) << sectorLegsKm.getTotalDistance() << " km" << endl;
        cout << "Remaining Battery Charge: " << batteryPercent << "%" << endl;
    }
};

class SwarmMarshal {
public:
    void triggerReturnToHome(SwarmAgent& agent) {
        agent.autonomousMode = false;
        cout << "Swarm Marshal Override -> Return-to-Home beacon locked for " << agent.callsign << endl;
    }
};

int main() {
    MobileHiveTruck roverHive("HIVE-CONVOY-04", 640.0);

    ReconQuadcopter* waspOne = new ReconQuadcopter("WASP-ALPHA", "5.8GHz-MESH", 14.50, 3.2, 60.0, &roverHive, 68);
    ReconQuadcopter* waspTwo = new ReconQuadcopter("WASP-BRAVO", "5.8GHz-MESH", 11.20, 15.8, 60.0, &roverHive, 54);

    if (*waspOne == *waspTwo) {
        cout << "Mesh Handshake Verified: Both drones share the same RF band." << endl;
    }

    *waspOne += 25;

    SwarmAgent* swarmSquad[2] = { waspOne, waspTwo };

    for (int i = 0; i < 2; i++) {
        try {
            swarmSquad[i]->executeSortie();
        } catch (const SignalJammingException& e) {
            cout << "EXCEPTION CAUGHT -> " << e.what() << endl;
        }
    }

    SwarmMarshal marshal;
    marshal.triggerReturnToHome(*waspOne);

    cout << "\nAirborne Swarm Units: " << SwarmAgent::airborneUnits << endl;

    for (int i = 0; i < 2; i++) {
        delete swarmSquad[i];
    }

    cout << "Airborne Units After Docking: " << SwarmAgent::airborneUnits << endl;

    return 0;
}A.cp
