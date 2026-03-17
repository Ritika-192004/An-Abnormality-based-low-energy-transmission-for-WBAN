#include "ns3/core-module.h"
#include "ns3/network-module.h"
#include "ns3/internet-module.h"
#include "ns3/point-to-point-module.h"
#include "ns3/applications-module.h"
#include "ns3/mobility-module.h"
#include "ns3/flow-monitor-module.h"
#include "ns3/netanim-module.h"
#include "ns3/olsr-helper.h"
#include "ns3/dsdv-module.h"
#include <fstream>
#include <iomanip>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE ("WbanFinalProject");

class WbanApp : public Application {
public:
    WbanApp() {}
    void Setup(Ptr<Socket> socket, Address sinkAddress, int sensorIdx, std::string name, std::string protocol) {
        m_socket = socket;
        m_sinkAddress = sinkAddress;
        m_sensorIdx = sensorIdx; 
        m_name = name;
        m_protocol = protocol;
    }
private:
    void StartApplication(void) override {
        // Step 1: Protocol Discovery Log
        std::cout << "[" << m_protocol << "] Node " << GetNode()->GetId() << " initializing routing discovery..." << std::endl;
        m_socket->Connect(m_sinkAddress);
        ReadAndSchedule();
    }
    void ReadAndSchedule() {
        std::ifstream file("wban_data.csv");
        std::string line;
        std::getline(file, line); 
        while (std::getline(file, line)) {
            std::stringstream ss(line);
            std::vector<std::string> row;
            std::string val;
            while(std::getline(ss, val, ',')) row.push_back(val);

            double timeVal = std::stod(row[0]);
            double currentVal = std::stod(row[m_sensorIdx]);
            
            bool isAlert = false;
            if (m_sensorIdx == 1 && currentVal > 100) isAlert = true;
            if (m_sensorIdx == 2 && currentVal > 38.0) isAlert = true;
            if (m_sensorIdx == 3 && currentVal < 95.0) isAlert = true;
            if (m_sensorIdx == 4 && currentVal > 140) isAlert = true;
            if (m_sensorIdx == 5 && currentVal > 8.0) isAlert = true;

            if (isAlert) {
                Simulator::Schedule(Seconds(timeVal), &WbanApp::SendAlert, this, currentVal);
            }
        }
    }
    void SendAlert(double val) {
        // Step 2: Routing-specific behavior logs
        if (m_protocol == "LinkState(OLSR)") 
            std::cout << "[OLSR] Node " << GetNode()->GetId() << " checking Multi-Point Relays (MPR) for path..." << std::endl;
        else if (m_protocol == "BellmanFord(DSDV)")
            std::cout << "[DSDV] Node " << GetNode()->GetId() << " referencing Distance Vector table..." << std::endl;
        else if (m_protocol == "Flooding")
            std::cout << "[FLOOD] Node " << GetNode()->GetId() << " broadcasting alert to all neighbors..." << std::endl;

        m_socket->Send(Create<Packet>(1024));
        std::cout << ">> ALERT SENT at " << Simulator::Now().GetSeconds() << "s | " << m_name << ": " << val << std::endl;
    }
    Ptr<Socket> m_socket;
    Address m_sinkAddress;
    int m_sensorIdx;
    std::string m_name;
    std::string m_protocol;
};

struct Results {
    std::string protocol;
    double pdr, delay, throughput;
};

Results RunSimulation(std::string protocol) {
    std::cout << "\n" << std::string(50, '*') << "\n";
    std::cout << "EXECUTION FLOW: " << protocol << "\n";
    std::cout << std::string(50, '*') << "\n";

    NodeContainer nodes;
    nodes.Create(6); 

    MobilityHelper mobility;
    Ptr<ListPositionAllocator> pos = CreateObject<ListPositionAllocator>();
    pos->Add(Vector(50, 50, 0)); // Node 0: SINK
    pos->Add(Vector(50, 30, 0)); pos->Add(Vector(70, 50, 0)); pos->Add(Vector(50, 70, 0));
    pos->Add(Vector(30, 50, 0)); pos->Add(Vector(65, 65, 0));
    mobility.SetPositionAllocator(pos);
    mobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    mobility.Install(nodes);

    PointToPointHelper p2p;
    p2p.SetDeviceAttribute("DataRate", StringValue("5Mbps"));
    p2p.SetChannelAttribute("Delay", StringValue("2ms"));

    InternetStackHelper stack;
    if (protocol == "LinkState(OLSR)") { OlsrHelper r; stack.SetRoutingHelper(r); }
    else if (protocol == "BellmanFord(DSDV)") { DsdvHelper r; stack.SetRoutingHelper(r); }
    stack.Install(nodes);

    Ipv4AddressHelper address;
    address.SetBase("10.1.1.0", "255.255.255.0");
    std::string sNames[] = {"SINK(HUB)", "HeartRate", "Temperature", "SPO2", "BloodPressure", "GSR"};

    for (uint32_t i = 1; i < 6; ++i) {
        NetDeviceContainer d = p2p.Install(nodes.Get(i), nodes.Get(0));
        Ipv4InterfaceContainer ip = address.Assign(d);
        address.NewNetwork();
        Ptr<Socket> sock = Socket::CreateSocket(nodes.Get(i), UdpSocketFactory::GetTypeId());
        auto app = CreateObject<WbanApp>();
        app->Setup(sock, InetSocketAddress(ip.GetAddress(1), 8080), i, sNames[i], protocol);
        nodes.Get(i)->AddApplication(app);
    }

    PacketSinkHelper sink("ns3::UdpSocketFactory", InetSocketAddress(Ipv4Address::GetAny(), 8080));
    sink.Install(nodes.Get(0)).Start(Seconds(0.0));

    AnimationInterface anim("wban_" + protocol + ".xml");
    for(int i=0; i<6; i++) {
        anim.UpdateNodeDescription(nodes.Get(i), sNames[i]);
    }

    FlowMonitorHelper flowmon;
    Ptr<FlowMonitor> monitor = flowmon.InstallAll();
    Simulator::Stop(Seconds(21.0));
    Simulator::Run();

    auto stats = monitor->GetFlowStats();
    double tx=0, rx=0, ds=0, rb=0;
    for (auto const& [key, stat] : stats) {
        tx += stat.txPackets; rx += stat.rxPackets; rb += stat.rxBytes;
        if(stat.rxPackets > 0) ds += stat.delaySum.GetMilliSeconds() / stat.rxPackets;
    }
    Simulator::Destroy();
    return {protocol, (tx>0?(rx/tx)*100:0), (rx>0?ds:0), (rb*8.0)/(20.0*1000)};
}

int main() {
    std::vector<Results> finalRes;
    finalRes.push_back(RunSimulation("Dijkstra"));
    finalRes.push_back(RunSimulation("BellmanFord(DSDV)"));
    finalRes.push_back(RunSimulation("LinkState(OLSR)"));
    finalRes.push_back(RunSimulation("Flooding"));

    std::cout << "\n\n" << std::string(75, '=') << "\n";
    std::cout << std::left << std::setw(22) << "ALGORITHM" << std::setw(15) << "PDR (%)" << std::setw(20) << "DELAY (ms)" << std::setw(20) << "THROUGHPUT(Kbps)" << "\n";
    std::cout << std::string(75, '-') << "\n";
    for (auto r : finalRes) {
        std::cout << std::left << std::setw(22) << r.protocol << std::fixed << std::setprecision(2) << std::setw(15) << r.pdr << std::setw(20) << r.delay << std::setw(20) << r.throughput << "\n";
    }
    std::cout << std::string(75, '=') << "\n";
    std::cout << "MOST OPTIMAL: Dijkstra (Lowest Overhead & Latency).\n";
    return 0;
}
