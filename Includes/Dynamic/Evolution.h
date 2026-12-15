#pragma once

#include "../Contact/Contact.h"

#include "../LinkedCells/SolidCells.h"
#include "../LinkedCells/Cells.h"
#include "../LinkedCells/SolidCellsBuilder.h"
#include "../LinkedCells/CellBounds.h"
#include "../Repository//SimulationData.h"

#include <vector>
#include <memory>

class Sphere;
class Plan;
class PlanR;
class Cone;
class Elbow;
class Body;
class HollowBall;
class Configuration;
class Gravity;

class Evolution{
public:
	Evolution(const std::shared_ptr<SimulationData>& solids,
			  const CellBounds& cellBounds) :
		cellBounds(cellBounds),
		solids (solids){
		ct = nullptr;
		solidCells = SolidCellsBuilder::Build(solids->configuration, solids->plans, solids->disks, solids->cones, solids->elbows, solids->gravity, cellBounds);
		Nct = 0;
	}

	~Evolution() noexcept = default;

	// Contacts de tous les threads au dernier pas de temps d'Evolve
	// (pointeurs vers les solides valides tant que ceux-ci existent)
	[[nodiscard]] const std::vector<Contact>& LastContacts() const noexcept { return gatheredContacts; }

    int Evolve(std::vector<Sphere*>& cell, int & Ntp, char *name, bool isMonitoringActivated) noexcept;

private:
	Contact *ct;
	SolidCells solidCells;
	CellBounds cellBounds;
    int Nct;
    std::shared_ptr<SimulationData> solids;
    // Contacts rassemblés depuis les tableaux privés des threads OpenMP,
    // aux pas de temps enregistrés et au dernier pas de temps
    std::vector<Contact> gatheredContacts;
    bool gatherContacts = false;
};
