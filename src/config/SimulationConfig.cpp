//=================================================================================================
/*!
 *  \file src/config/SimulationConfig.cpp
 *  \brief Implementation of the SimulationConfig class
 *
 *  Copyright (C) 2023 Raphael Muenster
 *
 *  This file is part of pe.
 *
 *  pe is free software: you can redistribute it and/or modify it under the terms of the GNU
 *  General Public License as published by the Free Software Foundation, either version 3 of the
 *  License, or (at your option) any later version.
 *
 *  pe is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even
 *  the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 *  General Public License for more details.
 *
 *  You should have received a copy of the GNU General Public License along with pe. If not,
 *  see <http://www.gnu.org/licenses/>.
 */
//=================================================================================================


//*************************************************************************************************
// Includes
//*************************************************************************************************

#include <pe/config/SimulationConfig.h>
#include <limits>
#include <stdexcept>
#include <pe/util/CheckpointMetadata.h>
#include <fstream>
#include <stdexcept>
#if HAVE_JSON
#include <nlohmann/json.hpp>
#endif


namespace pe {

//=================================================================================================
//
//  CONSTRUCTOR
//
//=================================================================================================

//*************************************************************************************************
/*!\brief Default constructor for SimulationConfig.
 *
 * Initializes all simulation parameters with default values suitable for typical
 * rigid body simulations. These defaults can be overridden using the setter methods.
 */
SimulationConfig::SimulationConfig()
    : timesteps_(15000)
    , stepsize_(0.001)
    , substeps_(1)
    , processesX_(3)
    , processesY_(3)
    , processesZ_(3)
    , cfdRank_(1)
    , cfdDomainMin_(0.0, 0.0, 0.0)
    , cfdDomainMax_(0.0, 0.0, 0.0)
    , seed_(12345)
    , verbose_(false)
    , vtk_(true)
    , visspacing_(50)
    , pointerspacing_(100)
    , useCheckpointer_(true)
    , checkpoint_path_("checkpoints/")
    , resume_(false)
    , resumeCheckpointFile_("../start.1")
    , resumeExpectedTimeSet_(false)
    , resumeExpectedTime_(0.0)
    , resumeTimeToleranceSteps_(defaultResumeTimeToleranceSteps)
    , resumeExpectedStep_(-1)
    , resumeExpectationFromDriver_(false)
    , volumeFraction_(0.3)
    , benchRadius_(0.0015)
    , seedMode_("file")
    , seedMinGap_(-1.0)
    , seedAllowContact_(false)
    , seedDomain_("box")
    , seedCylinderCenter_(0.0, 0.0, 0.0)
    , seedCylinderRadius_(-1.0)
    , seedCylinderAxis_("z")
    , periodicX_(false)
    , periodicY_(false)
    , periodicZ_(false)
    , fluidizationSpacingFactor_(0.1)
    , benchStartPosition_(1.0, 0.01, 0.1275)
    , benchUseConfigStart_(false)
    , initialParticleVelocity_(0.0, 0.0, 0.0)
    , domainBoundaryEnabled_(true)
    , domainBoundaryFilePath_("atc_boundary_param_zero.obj")
    , domainBoundaryPosition_(0.000006, -2.25096, 0.08719)
    , domainBoundaryFixed_(true)
    , domainBoundaryVisible_(true)
    , domainBoundaryDistanceMapEnabled_(true)
    , domainBoundaryDistanceMapResolution_(128)
    , domainBoundaryDistanceMapTolerance_(6)
    , domainBoundaryInvertDistanceMap_(true)
    , domainBoundaryWriteDistanceMapVti_(true)
    , domainBoundaryDistanceMapVtiFile_("atc_boundary_distancemap.vti")
    , packingMethod_(PackingMethod::Grid)
    , xyzFilePath_("")
    , particleShape_("sphere")
    , particleMotion_("fixed")
    , semiAxes_(0.0, 0.0, 0.0)
    , particleAxis_(1.0, 0.0, 0.0)
    , angularDofMask_(1.0, 1.0, 1.0)
    , hasAngularDofMask_(false)
    , particleDensity_(1.0)
    , fluidViscosity_(1.0)
    , fluidDensity_(1.0)
    , gravity_(0.0, 0.0, -9.81)
    , lubricationHysteresisDelta_(1e-3)
    , lubricationBlendFraction_(0.0)
    , contactHysteresisDelta_(1e-9)
    , alphaImpulseCap_(1.0)
    , minEpsLub_(1e-8)
    // Production defaults: Kroupa-2016 model with the relative outer cutoff. Pin
    // lubricationModel_="legacy" + lubricationCutoffFactor_=0 to reproduce the
    // pre-2026 behavior (see doc/technical-notes/lubrication-production-design.md §5).
    , lubricationEnabled_(false)
    , lubricationModel_("kroupa2016")
    , lubricationIntegration_("semi-implicit")
    , lubricationTangential_(true)
    , lubricationTwisting_(true)
    , lubricationSlipCorrection_(true)
    , lubricationOnSeparation_(true)
    , lubricationWallTerms_(true)
    , lubricationCylinderWallTerms_(false)
    , lubricationEpsCritical_(0.1)
    , lubricationCutoffFactor_(0.5)
    , lubricationMeshClampFactor_(0.0)
    , lubricationAabbInflation_(true)
    , lubricationCutoff_(0.0)
    , lubricationSlipLength_(0.0)
    , boxWallsEnabled_(false)
    , cylinderWallEnabled_(false)
    , cylinderWallRadius_(-1.0)
    , zWallsEnabled_(false)
    , zWallVelocityTop_(0.0)
    , zWallVelocityBottom_(0.0)
    , restitution_(0.0)
    , staticFriction_(0.1)
    , dynamicFriction_(0.05)
    , restitutionEnabled_(false)
    , restitutionThreshold_(0.0)
    , restitutionScheme_("post-pass")
    , restitutionIterations_(4)
    , restitutionMaxIterations_(24)
    , restitutionCheckInterval_(4)
    , restitutionAbsTolerance_(1e-4)
    , restitutionRelTolerance_(1e-3)
    , serialEnableEscapeReinsertion_(false)
    , serialEnableStuckDiagnostics_(false)
    , serialReinsertionSafetyMargin_(0.02)
    , serialReinsertionSafePositions_()
    , serialStuckDetectionWindow_(50)
    , serialStuckDisplacementThreshold_(0.01)
    , serialStuckWallDistanceThreshold_(0.05)
    , serialEnableSpherePositionLog_(false)
    , serialSpherePositionLogSpacing_(50)
    , centerlineVertices_()
    , totalCenterlineLength_(0.0)
{
    serialReinsertionSafePositions_.push_back(Vec3(-0.5, -2.65, 0.0));
    serialReinsertionSafePositions_.push_back(Vec3(-0.5, -2.5, 0.0));
    serialReinsertionSafePositions_.push_back(Vec3(0.0, -2.5, 0.0));
}
//=================================================================================================


//=================================================================================================
//
//  SINGLETON ACCESSOR
//
//=================================================================================================

//*************************************************************************************************
/*!\brief Singleton accessor for SimulationConfig.
 *
 * \return Reference to the singleton SimulationConfig instance.
 *
 * This function implements the singleton pattern to ensure only one instance of
 * SimulationConfig exists throughout the application lifetime.
 */
SimulationConfig& SimulationConfig::getInstance() {
    static SimulationConfig instance;
    return instance;
}
//=================================================================================================




//=================================================================================================
//
//  CONFIGURATION LOADING
//
//=================================================================================================

//*************************************************************************************************
/*!\brief Loads simulation configuration from a JSON file.
 *
 * \param fileName Path to the JSON configuration file.
 * \return void
 *
 * This function reads a JSON file and populates the SimulationConfig singleton with the
 * values found in the file. Only the parameters present in the JSON file are updated;
 * parameters not in the file retain their default values.
 *
 * \note Requires HAVE_JSON to be enabled during compilation (CMake option PE_USE_JSON). Without
 *       JSON support the function throws std::runtime_error instead of ignoring the file.
 *
 * \exception std::runtime_error If the file cannot be opened, or if pe was built without JSON support.
 * \exception std::invalid_argument If the packingMethod_ value is invalid.
 */
#if HAVE_JSON
namespace {

//! A sweep count (restitutionIterations_, restitutionMaxIterations_): a json integer in
//! [1, INT_MAX], checked before any conversion.
int parseRestitutionCount(const nlohmann::json& value, const char* key) {
    const std::string range = std::string(key) + " must be an integer in [1, " +
                              std::to_string(std::numeric_limits<int>::max()) + "], got " + value.dump();
    if (!value.is_number_integer())
        throw std::invalid_argument(range);
    const bool inRange = value.is_number_unsigned()
        ? value.get<unsigned long long>() <= static_cast<unsigned long long>(std::numeric_limits<int>::max())
        : value.get<long long>() >= 1 && value.get<long long>() <= std::numeric_limits<int>::max();
    if (!inRange || (value.is_number_unsigned() && value.get<unsigned long long>() < 1))
        throw std::invalid_argument(range);
    return static_cast<int>(value.get<long long>());
}

//! A tolerance (restitutionAbsTolerance_, restitutionRelTolerance_): a json number, finite and >= 0
//! (the range is checked by the setter).
real parseRestitutionTolerance(const nlohmann::json& value, const char* key) {
    if (!value.is_number())
        throw std::invalid_argument(std::string(key) + " must be a number >= 0, got " + value.dump());
    return value.get<real>();
}

}  // namespace
#endif

void SimulationConfig::loadFromFile(const std::string &fileName) {

#if HAVE_JSON
    // Open the configuration file
    std::ifstream file(fileName);
    if (!file.is_open()) {
        throw std::runtime_error("Could not open config file: " + fileName);
    }

    // Parse the JSON file using nlohmann::json
    nlohmann::json j;
    file >> j;

    // Retrieve the singleton instance of SimulationConfig
    SimulationConfig &config = getInstance();

    // Set time parameters
    if (j.contains("timesteps_"))
        config.setTimesteps(j["timesteps_"].get<size_t>());
    if (j.contains("stepsize_"))
        config.setStepsize(j["stepsize_"].get<real>());
    if (j.contains("substeps_"))
        config.setSubsteps(j["substeps_"].get<int>());

    // Set process parameters
    if (j.contains("processesX_"))
        config.setProcessesX(j["processesX_"].get<int>());
    if (j.contains("processesY_"))
        config.setProcessesY(j["processesY_"].get<int>());
    if (j.contains("processesZ_"))
        config.setProcessesZ(j["processesZ_"].get<int>());
    if (j.contains("cfdRank_"))
        config.setCfdRank(j["cfdRank_"].get<int>());

    // Set random number generator parameter
    if (j.contains("seed_"))
        config.setSeed(j["seed_"].get<size_t>());

    // Set verbose mode
    if (j.contains("verbose_"))
        config.setVerbose(j["verbose_"].get<bool>());

    // Set VTK visualization flag
    if (j.contains("vtk_"))
        config.setVtk(j["vtk_"].get<bool>());

    // Set visualization parameters
    if (j.contains("visspacing_"))
        config.setVisspacing(j["visspacing_"].get<unsigned int>());

    // Set the number of steps between checkpoints
    if (j.contains("pointerspacing_"))
        config.setPointerspacing(j["pointerspacing_"].get<unsigned int>());

    // Set checkpointer usage
    if (j.contains("useCheckpointer_"))
        config.setUseCheckpointer(j["useCheckpointer_"].get<bool>());

    // Set resume
    if (j.contains("resume_"))
        config.setResume(j["resume_"].get<bool>());

    // Set the checkpoint file name/path to load for resume mode
    if (j.contains("resumeCheckpointFile_"))
        config.setResumeCheckpointFile(j["resumeCheckpointFile_"].get<std::string>());

    // Set the checkpoint path (assuming the JSON key is a string)
    if (j.contains("checkpoint_path_"))
        config.setCheckpointPath(boost::filesystem::path(j["checkpoint_path_"].get<std::string>()));

    // A resume expectation may come from the deck or from set_pe_resume_expectation_, never both.
    // loadFromFile() runs inside the setup entry point, i.e. after the driver's call, so a deck key
    // would silently win over an expectation the driver believes it set. Refusing is the only
    // reading of that situation that cannot mislead.
    const bool deckDeclaresExpectation =
        j.contains("resumeExpectedTime_") || j.contains("resumeExpectedStep_") ||
        j.contains("resumeExpectedTag_");
    if (deckDeclaresExpectation && config.getResumeExpectationFromDriver()) {
        throw std::runtime_error(
            "Resume expectation declared twice: the driver called set_pe_resume_expectation_ and "
            "the deck also sets resumeExpectedTime_/resumeExpectedStep_/resumeExpectedTag_. The "
            "deck is parsed after the driver's call and would silently override it. Remove one.");
    }

    if (j.contains("resumeExpectedTime_"))
        config.setResumeExpectedTime(j["resumeExpectedTime_"].get<real>());

    if (j.contains("resumeTimeToleranceSteps_"))
        config.setResumeTimeToleranceSteps(j["resumeTimeToleranceSteps_"].get<real>());

    if (j.contains("resumeExpectedStep_")) {
        const long long expectedStep = j["resumeExpectedStep_"].get<long long>();
        config.setResumeExpectedStep(expectedStep);
    }

    if (j.contains("resumeExpectedTag_"))
        config.setResumeExpectedTag(j["resumeExpectedTag_"].get<std::string>());

    // Set simulation parameters
    if (j.contains("volumeFraction_"))
        config.setVolumeFraction(j["volumeFraction_"].get<real>());

    if (j.contains("benchRadius_"))
        config.setBenchRadius(j["benchRadius_"].get<real>());

    if (j.contains("seedMode_"))
        config.setSeedMode(j["seedMode_"].get<std::string>());

    if (j.contains("seedMinGap_"))
        config.setSeedMinGap(j["seedMinGap_"].get<real>());

    if (j.contains("seedAllowContact_"))
        config.setSeedAllowContact(j["seedAllowContact_"].get<bool>());

    if (j.contains("seedDomain_"))
        config.setSeedDomain(j["seedDomain_"].get<std::string>());

    if (j.contains("seedCylinderCenter_")) {
        if (j["seedCylinderCenter_"].is_array() &&
            j["seedCylinderCenter_"].size() == 3) {
            Vec3 seedCylinderCenter(j["seedCylinderCenter_"][0].get<real>(),
                                    j["seedCylinderCenter_"][1].get<real>(),
                                    j["seedCylinderCenter_"][2].get<real>());
            config.setSeedCylinderCenter(seedCylinderCenter);
        }
    }

    if (j.contains("seedCylinderRadius_"))
        config.setSeedCylinderRadius(j["seedCylinderRadius_"].get<real>());

    if (j.contains("seedCylinderAxis_"))
        config.setSeedCylinderAxis(j["seedCylinderAxis_"].get<std::string>());

    if (j.contains("periodicX_"))
        config.setPeriodicX(j["periodicX_"].get<bool>());

    if (j.contains("periodicY_"))
        config.setPeriodicY(j["periodicY_"].get<bool>());

    if (j.contains("periodicZ_"))
        config.setPeriodicZ(j["periodicZ_"].get<bool>());

    if (j.contains("fluidizationSpacingFactor_"))
        config.setFluidizationSpacingFactor(j["fluidizationSpacingFactor_"].get<real>());

    // Set benchmark start position vector
    if (j.contains("benchStartPosition_")) {
        if (j["benchStartPosition_"].is_array() && j["benchStartPosition_"].size() == 3) {
            Vec3 benchStartPosition(j["benchStartPosition_"][0].get<real>(),
                                   j["benchStartPosition_"][1].get<real>(),
                                   j["benchStartPosition_"][2].get<real>());
            config.setBenchStartPosition(benchStartPosition);
        }
    }

    if (j.contains("benchUseConfigStart_"))
        config.setBenchUseConfigStart(j["benchUseConfigStart_"].get<bool>());

    if (j.contains("initialParticleVelocity_")) {
        if (j["initialParticleVelocity_"].is_array() &&
            j["initialParticleVelocity_"].size() == 3) {
            Vec3 initialParticleVelocity(j["initialParticleVelocity_"][0].get<real>(),
                                         j["initialParticleVelocity_"][1].get<real>(),
                                         j["initialParticleVelocity_"][2].get<real>());
            config.setInitialParticleVelocity(initialParticleVelocity);
        }
    }

    if (j.contains("domainBoundary_")) {
        const nlohmann::json& boundary = j["domainBoundary_"];
        if (!boundary.is_object()) {
            throw std::invalid_argument("domainBoundary_ must be a JSON object");
        }

        if (boundary.contains("enabled"))
            config.setDomainBoundaryEnabled(boundary["enabled"].get<bool>());

        if (boundary.contains("file"))
            config.setDomainBoundaryFilePath(boost::filesystem::path(boundary["file"].get<std::string>()));

        if (boundary.contains("position")) {
            const nlohmann::json& position = boundary["position"];
            if (!position.is_array() || position.size() != 3) {
                throw std::invalid_argument("domainBoundary_.position must be a [x, y, z] array");
            }
            config.setDomainBoundaryPosition(Vec3(position[0].get<real>(),
                                                  position[1].get<real>(),
                                                  position[2].get<real>()));
        }

        if (boundary.contains("fixed"))
            config.setDomainBoundaryFixed(boundary["fixed"].get<bool>());

        if (boundary.contains("visible"))
            config.setDomainBoundaryVisible(boundary["visible"].get<bool>());

        if (boundary.contains("distanceMap")) {
            const nlohmann::json& distanceMap = boundary["distanceMap"];
            if (!distanceMap.is_object()) {
                throw std::invalid_argument("domainBoundary_.distanceMap must be a JSON object");
            }

            if (distanceMap.contains("enabled"))
                config.setDomainBoundaryDistanceMapEnabled(distanceMap["enabled"].get<bool>());

            if (distanceMap.contains("resolution"))
                config.setDomainBoundaryDistanceMapResolution(distanceMap["resolution"].get<int>());

            if (distanceMap.contains("tolerance"))
                config.setDomainBoundaryDistanceMapTolerance(distanceMap["tolerance"].get<int>());

            if (distanceMap.contains("invertForDomainBoundary"))
                config.setDomainBoundaryInvertDistanceMap(distanceMap["invertForDomainBoundary"].get<bool>());

            if (distanceMap.contains("writeVti"))
                config.setDomainBoundaryWriteDistanceMapVti(distanceMap["writeVti"].get<bool>());

            if (distanceMap.contains("vtiFile"))
                config.setDomainBoundaryDistanceMapVtiFile(
                    boost::filesystem::path(distanceMap["vtiFile"].get<std::string>()));
        }
    }

    if (j.contains("packingMethod_"))
        config.setPackingMethod(parsePackingMethod(j["packingMethod_"].get<std::string>()));

    if (j.contains("xyzFilePath_"))
        config.setXyzFilePath(boost::filesystem::path(j["xyzFilePath_"].get<std::string>()));

    // D6.1 non-spherical DNS drag (setter validates the shape string)
    if (j.contains("particleShape_"))
        config.setParticleShape(j["particleShape_"].get<std::string>());

    if (j.contains("particleMotion_"))
        config.setParticleMotion(j["particleMotion_"].get<std::string>());

    if (j.contains("semiAxes_")) {
        if (!j["semiAxes_"].is_array() || j["semiAxes_"].size() != 3)
            throw std::invalid_argument("semiAxes_ must be an array of 3 reals");
        config.setSemiAxes(Vec3(j["semiAxes_"][0].get<real>(),
                                j["semiAxes_"][1].get<real>(),
                                j["semiAxes_"][2].get<real>()));
    }

    if (j.contains("particleAxis_")) {
        if (!j["particleAxis_"].is_array() || j["particleAxis_"].size() != 3)
            throw std::invalid_argument("particleAxis_ must be an array of 3 reals");
        config.setParticleAxis(Vec3(j["particleAxis_"][0].get<real>(),
                                    j["particleAxis_"][1].get<real>(),
                                    j["particleAxis_"][2].get<real>()));
    }

    // Optional angular DOF mask for the rotationOnly path: exactly 3 entries, each exactly
    // 0 or 1 (a mask multiplies the angular velocity component-wise, so anything else would
    // be a silent damping factor rather than a lock).
    if (j.contains("angularDofMask_")) {
        const auto& m = j["angularDofMask_"];
        if (!m.is_array() || m.size() != 3)
            throw std::invalid_argument("angularDofMask_ must be an array of 3 entries, each 0 or 1");
        Vec3 mask;
        for (std::size_t i = 0; i < 3; ++i) {
            if (!m[i].is_number())
                throw std::invalid_argument("angularDofMask_ must be an array of 3 entries, each 0 or 1");
            const real value = m[i].get<real>();
            if (value != real(0) && value != real(1))
                throw std::invalid_argument("angularDofMask_ entries must be exactly 0 or 1");
            mask[i] = value;
        }
        config.setAngularDofMask(mask);
    }

    // Set particle density
    if (j.contains("particleDensity_"))
        config.setParticleDensity(j["particleDensity_"].get<real>());

    // Set fluid viscosity
    if (j.contains("fluidViscosity_"))
        config.setFluidViscosity(j["fluidViscosity_"].get<real>());

    // Set fluid density
    if (j.contains("fluidDensity_"))
        config.setFluidDensity(j["fluidDensity_"].get<real>());

    // Set lubrication hysteresis blend half-width
    if (j.contains("lubricationHysteresisDelta_"))
        config.setLubricationHysteresisDelta(j["lubricationHysteresisDelta_"].get<real>());

    // Set the lubrication blend half-width as a fraction of the pair cutoff (0: the absolute one)
    if (j.contains("lubricationBlendFraction_"))
        config.setLubricationBlendFraction(j["lubricationBlendFraction_"].get<real>());

    // Set contact hysteresis blend half-width
    if (j.contains("contactHysteresisDelta_"))
        config.setContactHysteresisDelta(j["contactHysteresisDelta_"].get<real>());

    // Set lubrication impulse cap factor
    if (j.contains("alphaImpulseCap_"))
        config.setAlphaImpulseCap(j["alphaImpulseCap_"].get<real>());

    // Set lubrication gap regularization
    if (j.contains("minEpsLub_"))
        config.setMinEpsLub(j["minEpsLub_"].get<real>());

    // Lubrication model switches and parameters
    // (setters of the string enums validate and throw on unknown values)
    if (j.contains("lubricationEnabled_"))
        config.setLubricationEnabled(j["lubricationEnabled_"].get<bool>());

    if (j.contains("lubricationModel_"))
        config.setLubricationModel(j["lubricationModel_"].get<std::string>());

    if (j.contains("lubricationIntegration_"))
        config.setLubricationIntegration(j["lubricationIntegration_"].get<std::string>());

    if (j.contains("lubricationTangential_"))
        config.setLubricationTangential(j["lubricationTangential_"].get<bool>());

    if (j.contains("lubricationTwisting_"))
        config.setLubricationTwisting(j["lubricationTwisting_"].get<bool>());

    if (j.contains("lubricationSlipCorrection_"))
        config.setLubricationSlipCorrection(j["lubricationSlipCorrection_"].get<bool>());

    if (j.contains("lubricationOnSeparation_"))
        config.setLubricationOnSeparation(j["lubricationOnSeparation_"].get<bool>());

    if (j.contains("lubricationWallTerms_"))
        config.setLubricationWallTerms(j["lubricationWallTerms_"].get<bool>());

    // Sphere-cylinder lubrication (lateral surfaces of cylinders and inner cylinders); off by default
    if (j.contains("lubricationCylinderWallTerms_"))
        config.setLubricationCylinderWallTerms(j["lubricationCylinderWallTerms_"].get<bool>());

    if (j.contains("lubricationEpsCritical_"))
        config.setLubricationEpsCritical(j["lubricationEpsCritical_"].get<real>());

    if (j.contains("lubricationCutoffFactor_"))
        config.setLubricationCutoffFactor(j["lubricationCutoffFactor_"].get<real>());

    if (j.contains("lubricationMeshClampFactor_"))
        config.setLubricationMeshClampFactor(j["lubricationMeshClampFactor_"].get<real>());

    if (j.contains("lubricationAabbInflation_"))
        config.setLubricationAabbInflation(j["lubricationAabbInflation_"].get<bool>());

    // Pairwise lubrication in the EL solver (surface-gap trigger + slip length).
    // lubricationEnabled_ is the shared master switch, read once above.
    if (j.contains("lubricationCutoff_"))
        config.setLubricationCutoff(j["lubricationCutoff_"].get<real>());
    if (j.contains("lubricationSlipLength_"))
        config.setLubricationSlipLength(j["lubricationSlipLength_"].get<real>());

    // Plane-Couette z-walls (global planes with tangential x-velocity)
    // Closed container: six fixed global planes on the CFD domain box
    if (j.contains("boxWallsEnabled_"))
        config.setBoxWallsEnabled(j["boxWallsEnabled_"].get<bool>());
    if (j.contains("cylinderWallEnabled_"))
        config.setCylinderWallEnabled(j["cylinderWallEnabled_"].get<bool>());
    if (j.contains("cylinderWallRadius_"))
        config.setCylinderWallRadius(j["cylinderWallRadius_"].get<real>());
    if (j.contains("zWallsEnabled_"))
        config.setZWallsEnabled(j["zWallsEnabled_"].get<bool>());
    if (j.contains("zWallVelocityTop_"))
        config.setZWallVelocityTop(j["zWallVelocityTop_"].get<real>());
    if (j.contains("zWallVelocityBottom_"))
        config.setZWallVelocityBottom(j["zWallVelocityBottom_"].get<real>());

    if (j.contains("restitution_"))
        config.setRestitution(j["restitution_"].get<real>());

    if (j.contains("staticFriction_"))
        config.setStaticFriction(j["staticFriction_"].get<real>());

    if (j.contains("dynamicFriction_"))
        config.setDynamicFriction(j["dynamicFriction_"].get<real>());

    // Restitution switch of the contact solver. Unlike the other keys these eight are resolved PER
    // DECK: an absent key means the default (off, 0, "post-pass", min 4 / max 24 sweeps, check
    // every 4, tolerance 1e-4 + 1e-3), never the value an earlier
    // deck of the same process left in the singleton. They are read and validated together and
    // assigned only if all are valid; restitutionIterations_ must be a json integer in [1, INT_MAX]
    // (1.9, 4.0, "4" and out-of-range values are refused, not converted).
    {
        bool enabled = SimulationConfig::defaultRestitutionEnabled();
        real threshold = SimulationConfig::defaultRestitutionThreshold();
        std::string scheme = SimulationConfig::defaultRestitutionScheme();
        int iterations = SimulationConfig::defaultRestitutionIterations();
        if (j.contains("restitutionEnabled_"))
            enabled = j["restitutionEnabled_"].get<bool>();
        if (j.contains("restitutionThreshold_"))
            threshold = j["restitutionThreshold_"].get<real>();
        if (j.contains("restitutionScheme_"))
            scheme = j["restitutionScheme_"].get<std::string>();
        if (j.contains("restitutionIterations_"))
            iterations = parseRestitutionCount(j["restitutionIterations_"], "restitutionIterations_");
        RestitutionStopKeys stop;
        if (j.contains("restitutionMaxIterations_"))
            stop.maxIterations = parseRestitutionCount(j["restitutionMaxIterations_"], "restitutionMaxIterations_");
        if (j.contains("restitutionCheckInterval_"))
            stop.checkInterval = parseRestitutionCount(j["restitutionCheckInterval_"], "restitutionCheckInterval_");
        if (j.contains("restitutionAbsTolerance_"))
            stop.absTolerance = parseRestitutionTolerance(j["restitutionAbsTolerance_"], "restitutionAbsTolerance_");
        if (j.contains("restitutionRelTolerance_"))
            stop.relTolerance = parseRestitutionTolerance(j["restitutionRelTolerance_"], "restitutionRelTolerance_");
        config.setRestitutionParams(enabled, threshold, scheme, iterations, stop);
    }

    if (j.contains("serialEnableEscapeReinsertion_"))
        config.setSerialEnableEscapeReinsertion(j["serialEnableEscapeReinsertion_"].get<bool>());

    if (j.contains("serialEnableStuckDiagnostics_"))
        config.setSerialEnableStuckDiagnostics(j["serialEnableStuckDiagnostics_"].get<bool>());

    if (j.contains("serialReinsertionSafetyMargin_"))
        config.setSerialReinsertionSafetyMargin(j["serialReinsertionSafetyMargin_"].get<real>());

    if (j.contains("serialReinsertionSafePositions_")) {
        std::vector<Vec3> positions;
        const nlohmann::json& points = j["serialReinsertionSafePositions_"];
        if (points.is_array()) {
            for (size_t i = 0; i < points.size(); ++i) {
                if (!points[i].is_array() || points[i].size() != 3) {
                    throw std::invalid_argument("serialReinsertionSafePositions_ entries must be [x, y, z] arrays");
                }
                positions.push_back(Vec3(points[i][0].get<real>(),
                                         points[i][1].get<real>(),
                                         points[i][2].get<real>()));
            }
        }
        config.setSerialReinsertionSafePositions(positions);
    }

    if (j.contains("serialStuckDetectionWindow_"))
        config.setSerialStuckDetectionWindow(j["serialStuckDetectionWindow_"].get<int>());

    if (j.contains("serialStuckDisplacementThreshold_"))
        config.setSerialStuckDisplacementThreshold(j["serialStuckDisplacementThreshold_"].get<real>());

    if (j.contains("serialStuckWallDistanceThreshold_"))
        config.setSerialStuckWallDistanceThreshold(j["serialStuckWallDistanceThreshold_"].get<real>());

    if (j.contains("serialEnableSpherePositionLog_"))
        config.setSerialEnableSpherePositionLog(j["serialEnableSpherePositionLog_"].get<bool>());

    if (j.contains("serialSpherePositionLogSpacing_"))
        config.setSerialSpherePositionLogSpacing(j["serialSpherePositionLogSpacing_"].get<unsigned int>());

    // Set gravity vector
    if (j.contains("gravity_")) {
        if (j["gravity_"].is_array() && j["gravity_"].size() == 3) {
            Vec3 gravity(j["gravity_"][0].get<real>(),
                        j["gravity_"][1].get<real>(),
                        j["gravity_"][2].get<real>());
            config.setGravity(gravity);
        }
    }

#else
    // JSON support is not available - throw error instead of silently ignoring
    throw std::runtime_error(
        "SimulationConfig::loadFromFile() called but PE library was built without JSON support.\n"
        "Please rebuild pe with -DPE_USE_JSON=ON to enable JSON configuration loading.\n"
        "Attempted to load: " + fileName
    );
#endif
}
//=================================================================================================

} // namespace pe
