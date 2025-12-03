#ifndef NEIGHBOR_SEARCH_DEMO_H_
#define NEIGHBOR_SEARCH_DEMO_H_

#include "biodynamo.h"
#include <mutex>
#include <iomanip>

namespace bdm {
namespace neighbor_search_demo {

// Simple agent class with behavior that counts neighbors
class DemoCell : public Cell {
  BDM_AGENT_HEADER(DemoCell, Cell, 1);
 public:
  DemoCell() {
    SetDiameter(10.0);  // 5.0 radius
    cell_id_ = next_id_++;
  }
  explicit DemoCell(const Real3& position) : DemoCell() {
    SetPosition(position);
  }
  
  int GetCellId() const { return cell_id_; }
  
 private:
  int cell_id_;
  static inline int next_id_ = 1;
};

// Behavior that counts neighbors
class NeighborCountingBehavior : public Behavior {
  BDM_BEHAVIOR_HEADER(NeighborCountingBehavior, Behavior, 1);
  
 public:
  void Run(Agent* agent) override {
    auto* cell = dynamic_cast<DemoCell*>(agent);
    if (!cell) return;
    
    // Count neighbors using ForEachNeighbor
    struct CounterFunctor : public Functor<void, Agent*, real_t> {

      CounterFunctor(Agent* source) { this_cell = dynamic_cast<DemoCell*>(source); }

      int count = 0;
      real_t volume = 0.0;
      DemoCell* this_cell;

      void operator()(Agent* neighbor, real_t sq_distance) override {
        if (auto* other_cell = dynamic_cast<DemoCell*>(neighbor)) {
          const real_t d = sqrt(sq_distance);

          real_t R = this_cell->GetDiameter()*0.5;
          real_t r = other_cell->GetDiameter()*0.5;
          volume += bdm::Math::kPi*(R+r-d)*(R+r-d)/(12.0*d)
                  * (d*d+2*d*r-3*r*r+2*d*R-3*R*R+6*r*R);

          count++;
        }
      }
    };
    
    auto pos = cell->GetPosition();
    CounterFunctor counter(cell);
    
    const real_t search_radius = 0.85 * cell->GetDiameter();
    real_t sq_radius = search_radius * search_radius;
    
    auto* ctxt = Simulation::GetActive()->GetExecutionContext();
    ctxt->ForEachNeighbor(counter, *cell, sq_radius);
    
    // printing (thread-safe)
    static std::mutex print_mutex;
    std::lock_guard<std::mutex> lock(print_mutex);
    std::cout << "Cell " << cell->GetCellId() << " at (" 
              << std::fixed << std::setprecision(1)
              << pos[0] << ", " << pos[1] << ", " << pos[2] 
              << ") found " << counter.count << " neighbors within radius " 
              << search_radius << " (intersection volume "
              << counter.volume << " out of total volume "
              << (4.0*bdm::Math::kPi/3.0*pow(search_radius,3)) << ")" << std::endl;
  }
};

inline int Simulate(int argc, const char** argv) {
  Simulation simulation(argc, argv);
  
  std::cout << "=====================================================\n";
  std::cout << "    BioDynaMo Neighborhood Search Demo\n";
  std::cout << "=====================================================\n";

  auto* sim = Simulation::GetActive();
  auto* ctxt = sim->GetExecutionContext();
  auto* rm = sim->GetResourceManager();
  auto* random = sim->GetRandom();

  auto seed = static_cast<uint64_t>(2==argc ? atoi(argv[1]) : time(nullptr));
  random->SetSeed(seed);
  
  std::cout << "Creating cells at random positions:\n";
  
  // Create cells with random positions
  const int ncells = 200;
  for (int i = 0; i < ncells; i++) {
    Real3 pos = {
      random->Uniform(0., 50.), random->Uniform(0., 50.), random->Uniform(0., 50.)
    };
    
    auto* cell = new DemoCell(pos);
    cell->AddBehavior(new NeighborCountingBehavior());
    rm->AddAgent(cell);
    
    std::cout << "Cell " << cell->GetCellId() << " at (" 
              << std::fixed << std::setprecision(1)
              << pos[0] << ", " << pos[1] << ", " << pos[2]
              << ") " << std::endl;
  }
  
  std::cout << "\n=====================================================\n";
  std::cout << "    Running BioDynaMo Simulation with Behaviors\n";
  std::cout << "=====================================================\n\n";
  
  // Run one simulation step - behaviors will execute and count neighbors
  sim->GetScheduler()->Simulate(1);
  
  std::cout << "\n=====================================================\n";
  std::cout << "Demo completed successfully!\n";
  std::cout << "=====================================================\n";
  return 0;
}

} // namespace neighbor_search_demo
} // namespace bdm

#endif // NEIGHBOR_SEARCH_DEMO_H_