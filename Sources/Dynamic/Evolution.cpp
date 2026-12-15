#include <ctime>

#include "../../Includes/Dynamic/Evolution.h"

#include <omp.h>

#include "../../Includes/ComputingForce.h"
#include "../../Includes/Configuration/Configuration.h"
#include "../../Includes/Dynamic/Move.h"
#include "../../Includes/Repository/ReadWrite.h"
#include "../../Includes/Contact/ContactDetection.h"
#include "../../Includes/Dynamic/Periodicity.h"
#include "../../Includes/Configuration/Gravity.h"
#include "../../Includes/Configuration/Monitoring.h"
#include "../../Includes/Solids/Sphere.h"
#include "../../Includes/LinkedCells/LinkedCellFiller.h"

int Evolution::Evolve(std::vector<Sphere *> &cell, int &Ntp, char *name, const bool isMonitoringActivated) noexcept {
    // Vrai quand le temps courant correspond à l'enregistrement n° Ntp
    auto isRecordTime = [&]() {
        const Configuration &c = solids->configuration;
        return fabs((c.TIME - c.t0) - Ntp * c.dts) < c.dt * 0.99 && (c.TIME - c.t0 > 0.);
    };
#pragma omp parallel shared(cell, Ntp, name, isMonitoringActivated) firstprivate(ct, cellBounds, Nct)
    {
        const double dt = solids->configuration.dt;
        ct = new Contact[18 * solids->spheres.size() + 75 * solids->bodies.size()];
#ifndef NOMP
        auto nthrd = omp_get_thread_num();
        auto thrd_start = omp_get_num_threads();
        int xstep = (cellBounds.EndX() - cellBounds.StartX()) / thrd_start;
        CellBounds thread_cellBounds;
        if (nthrd != thrd_start - 1) {
            thread_cellBounds = CellBounds(cellBounds.MinX(), cellBounds.MinY(), cellBounds.MinZ(),
                                           cellBounds.MaxX(), cellBounds.MaxY(), cellBounds.MaxZ(),
                                           cellBounds.StartX() + (nthrd) * xstep, cellBounds.StartY(),
                                           cellBounds.StartZ(),
                                           cellBounds.StartX() + (nthrd + 1) * xstep, cellBounds.EndY(),
                                           cellBounds.EndZ(),
                                           cellBounds.Lx(), cellBounds.Ly(), cellBounds.Lz(),
                                           cellBounds.XMin(), cellBounds.YMin(), cellBounds.ZMin());
        } else {
            thread_cellBounds = CellBounds(cellBounds.MinX(), cellBounds.MinY(), cellBounds.MinZ(),
                                           cellBounds.MaxX(), cellBounds.MaxY(), cellBounds.MaxZ(),
                                           cellBounds.StartX() + (nthrd) * xstep, cellBounds.StartY(),
                                           cellBounds.StartZ(),
                                           cellBounds.EndX(), cellBounds.EndY(), cellBounds.EndZ(),
                                           cellBounds.Lx(), cellBounds.Ly(), cellBounds.Lz(),
                                           cellBounds.XMin(), cellBounds.YMin(), cellBounds.ZMin());
        }
        printf("Thread %d/%d - cellbounds X : %d - %d [Step = %d]\n", nthrd+1, thrd_start, thread_cellBounds.StartX(),
               thread_cellBounds.EndX(), xstep);
#else
        CellBounds thread_cellBounds = this->cellBounds;
#endif

        // Sequential Version
        printf("Evolution\n");
        do {
#pragma omp barrier
#pragma omp single
            {
                solids->configuration.TIME += dt;
                // Position anticipation
                Move::moveContainer(solids->plans, solids->disks, solids->cones, solids->elbows,
                                    solids->configuration.TIME, dt / 2, solids->spheres, solids->gravity);
                solids->configuration.mas->Move(dt / 2);

                Move::moveSphere(solids->spheres, dt / 2);
                Move::upDateHollowBall(solids->hollowBalls, dt);

                solids->gravity.Move(solids->configuration.TIME, dt / 2);
                Move::moveBodies(solids->bodies, dt / 2, solids->spheres);
                PeriodicityPL(solids->spheres, solids->plans);

                // Linked Cells
                LinkedCellFiller::Fill(solids->spheres, solids->configuration, cell);
                // Initialization for the time step
                ComputeForce::InitForTimeStep(Nct, solids->spheres, solids->bodies, ct, solids->plans, solids->disks,
                                              solids->cones, solids->elbows);

                // Les contacts sont-ils à rassembler à ce pas de temps ?
                // (enregistrement prévu, ou dernier pas de temps pour les appelants d'Evolve)
                const bool recordDue = solids->configuration.record && isRecordTime();
                const bool lastStep = !(solids->configuration.TIME <= solids->configuration.Total -
                                        solids->configuration.dt * 0.99);
                gatherContacts = solids->configuration.outContact != 0 && (recordDue || lastStep);
                if (gatherContacts)
                    gatheredContacts.clear();
            }
            // Contact Detection
            Nct = 0;
            // Verison sequentiel normale
            ContactDetection::sphContact(thread_cellBounds, ct, Nct, cell);
#pragma omp single
            {
                ContactDetection::sphContainer(solids->spheres, solids->plans, solids->disks, solids->cones,
                                               solids->elbows, solids->hollowBalls, Nct, ct, cell, solidCells,
                                               solids->configuration.Rmax);
            }
            // Computing Force
            ComputeForce::Compute(ct, Nct, solids->configuration);
#pragma omp critical
            {
                ComputeForce::SumForceAndMomentum(ct, Nct);
            }
            // Chaque thread ne connaît que ses propres contacts (tableau privé) :
            // on les rassemble pour que l'export contienne tous les contacts
            if (gatherContacts) {
#pragma omp critical(gather_contacts)
                {
                    gatheredContacts.insert(gatheredContacts.end(), ct, ct + Nct);
                }
            }
#pragma omp barrier
#pragma omp single
            {
                Move::UpDateForceContainer(solids->spheres, solids->plans, solids->disks, solids->cones,
                                           solids->configuration.TIME, dt, solids->gravity);
                solids->configuration.mas->getForces();
                // Update Velocities
                Move::upDateVelocitySphere(solids->spheres, solids->gravity, dt);
                Move::upDateVelocityBodies(solids->bodies, solids->gravity, dt, solids->spheres);
                Move::upDateVelocityContainer(solids->plans, solids->disks, solids->cones, solids->elbows,
                                              solids->configuration.TIME, dt, solids->gravity);
                solids->configuration.mas->UpDateVelocity(dt);

                // Move
                Move::moveContainer(solids->plans, solids->disks, solids->cones, solids->elbows,
                                    solids->configuration.TIME, dt / 2, solids->spheres, solids->gravity);
                solids->configuration.mas->Move(dt / 2);
                Move::moveSphere(solids->spheres, dt / 2);
                Move::moveBodies(solids->bodies, dt / 2, solids->spheres);
                Move::upDateHollowBall(solids->hollowBalls, dt);

                solids->gravity.Move(solids->configuration.TIME, dt / 2);


                PeriodicityPL(solids->spheres, solids->plans);

                // Record data
                if (solids->configuration.record) {
                    if (isRecordTime()) {
                        ReadWrite::writeStartStopContainer(name, solids->plans, solids->disks, solids->cones,
                                                           solids->elbows);
                        ReadWrite::writeStartStopSphere(name, solids->spheres);
                        ReadWrite::writeStartStopBodies(name, solids->bodies, solids->spheres);
                        ReadWrite::writeStartStopData(name, solids->gravity, solids->configuration);
                        ReadWrite::writeStartStopHollowBall(name, solids->hollowBalls);

                        ReadWrite::writeOutContainer(name, Ntp, solids->plans, solids->disks, solids->cones,
                                                     solids->elbows, solids->configuration.outMode);
                        ReadWrite::writeOutSphere(name, Ntp, solids->spheres, solids->configuration.outMode);
                        ReadWrite::writeOutBodies(name, Ntp, solids->bodies, solids->configuration.outMode);
                        ReadWrite::writeOutHollowBall(name, Ntp, solids->hollowBalls);

                        if (solids->configuration.outContact != 0)
                            ReadWrite::writeOutContacts(name, Ntp, gatheredContacts, solids->configuration);
                        printf("Save File %d\t\ttime = %e\r", Ntp, solids->configuration.TIME);
                        fflush(stdout);
                        Ntp++;
                        if (isMonitoringActivated) {
                            Monitoring::getInstance().metrics(solids->configuration.TIME, solids->configuration.Total);
                        }
                    }
                }
            }
        } while (solids->configuration.TIME <= solids->configuration.Total - solids->configuration.dt * 0.99);
        printf("\n");
        delete[] ct;
    }
    return Ntp;
}