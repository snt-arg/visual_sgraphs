/**
 * This file is part of Visual S-Graphs (vS-Graphs).
 * Copyright (C) 2023-2025 SnT, University of Luxembourg
 *
 * 📝 Authors: Ali Tourani, Saad Ejaz, Hriday Bavle, Jose Luis Sanchez-Lopez, and Holger Voos
 *
 * vS-Graphs is free software: you can redistribute it and/or modify it under the terms
 * of the GNU General Public License as published by the Free Software Foundation, either
 * version 3 of the License, or (at your option) any later version.
 *
 * This software is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY;
 * without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details: https://www.gnu.org/licenses/
 */

#include "SemanticsManager.h"

namespace ORB_SLAM3
{
    SemanticsManager::SemanticsManager(Atlas *pAtlas)
    {
        mpAtlas = pAtlas;

        // Get the system parameters
        sysParams = SystemParams::GetParams();
    }

    void SemanticsManager::Run()
    {
        while (true)
        {
            // get the start time
            auto start = std::chrono::high_resolution_clock::now();

            // Update the ground plane, as it might have been updated
            // even when semantic segmentation did not detect any planes
            Plane *mainGroundPlane = mpAtlas->GetBiggestGroundPlane();
            if (mainGroundPlane != nullptr)
            {
                // Re-compute the transformation from ground to horizontal - maybe global eq. changed
                mPlanePoseMat = computePlaneToHorizontal(mainGroundPlane);

                // Filter planes with semantics
                filterGroundPlanes(mainGroundPlane);
                filterWallPlanes();
            }

            // Re-associate semantic planes if they get close to each other :)) after optimization
            if (sysParams->sem_seg.reassociate.enabled)
                Utils::reAssociateSemanticPlanes(mpAtlas);

            // Detect passages?
            if (sysParams->sem_seg.enable_passage_detection)
            {
                detectDoorsAndDoorways(mpAtlas);
                updatePassages(mpAtlas);
            }

            // Check for possible room candidates
            if (sysParams->room_seg.method == SystemParams::room_seg::Method::FREE_SPACE)
                detectRoom_FreeSpaceCluster();
            else if (sysParams->room_seg.method == SystemParams::room_seg::Method::GNN)
                detectRoom_GNN();

            // Re-associate rooms based on walls and clusters
            reAssociateRooms();

            // Check detected floors
            getUpdatedFloors();

            // wait until its intervalTime to run the next iteration
            auto end = std::chrono::high_resolution_clock::now();
            std::chrono::duration<double> elapsed = end - start;
            if (elapsed.count() < runInterval)
                std::this_thread::sleep_for(std::chrono::seconds(runInterval) - elapsed);
        }
    }

    std::vector<std::vector<Eigen::Vector3d>> SemanticsManager::getLatestSkeletonCluster()
    {
        unique_lock<std::mutex> lock(mMutexNewRooms);
        // Get the latest skeleton cluster from Atlas
        return mpAtlas->GetSkeletoClusterPoints();
    }

    std::vector<ORB_SLAM3::Room *> SemanticsManager::getLatestGNNRoomCandidates()
    {
        // [TODO]
    }

    void SemanticsManager::filterWallPlanes()
    {
        for (const auto &plane : mpAtlas->GetAllPlanes())
        {
            if (plane->getExpectedPlaneType() == ORB_SLAM3::Plane::planeVariant::WALL)
            {
                // wall validation based on the mPlanePoseMat
                // only works if the ground plane is set, needs the correction matrix: mPlanePoseMat
                Eigen::Vector3f transformedPlaneCoefficients = transformPlaneEqToGroundReference(plane->getGlobalEquation().coeffs());

                // if the transformed plane is vertical based on absolute value, then assign semantic, otherwise ignore
                // threshold should be leniently set (ideally with correct ground plane reference, this value should be close to 0.00)
                if (abs(transformedPlaneCoefficients(1)) > sysParams->sem_seg.max_tilt_wall)
                    plane->resetPlaneSemantics();
            }
        }
    }

    void SemanticsManager::filterGroundPlanes(Plane *groundPlane)
    {
        // discard ground planes that have height above a threshold from the biggest ground plane
        // [TODO] - Whether to use biggest ground plane or lowest ground plane?

        // get the median height of the plane to compute the threshold
        float threshY = computeGroundPlaneHeight(groundPlane) - sysParams->sem_seg.max_step_elevation;

        // go through all ground planes to check validity
        int groundPlaneId = groundPlane->getId();
        for (const auto &plane : mpAtlas->GetAllPlanes())
        {
            if (plane->getExpectedPlaneType() != ORB_SLAM3::Plane::planeVariant::GROUND || plane->getId() == groundPlaneId)
                continue;

            // if the plane is above the threshold (inverted y), then reset the plane semantics
            if (computeGroundPlaneHeight(plane) < threshY)
            {
                plane->resetPlaneSemantics();
                continue;
            }

            // filter here based on orientation of the plane (needs to be horizontal)
            Eigen::Vector3f transformedPlaneCoefficients = transformPlaneEqToGroundReference(plane->getGlobalEquation().coeffs());

            // if the transformed plane is horizontal based on absolute value, then assign semantic, otherwise ignore
            // threshold should be leniently set (ideally with correct ground plane reference, this value should be close to 0.00)
            if (abs(transformedPlaneCoefficients(0)) > sysParams->sem_seg.max_tilt_ground)
                plane->resetPlaneSemantics();
        }
    }

    void SemanticsManager::detectDoorsAndDoorways(ORB_SLAM3::Atlas *pAtlas)
    {
        // Variables
        mPlaneCloudCache.clear();
        mSupportedPassages.clear();
        mPassageRejections.clear();

        // The ground plane is needed as the vertical reference of doors and passages
        ORB_SLAM3::Plane *groundPlane = pAtlas->GetBiggestGroundPlane();
        if (groundPlane == nullptr)
            return;

        std::vector<ORB_SLAM3::KeyFrame *> allKFs = pAtlas->GetAllKeyFrames();
        if (allKFs.size() < 2)
            return;

        std::sort(allKFs.begin(), allKFs.end(),
                  [](const ORB_SLAM3::KeyFrame *a, const ORB_SLAM3::KeyFrame *b)
                  {
                      return a->mnId < b->mnId;
                  });

        const Eigen::Vector4d groundEq = getUpwardGroundEquation(groundPlane, allKFs);

        // Get all planes and filter only DOOR and WALL variants
        std::vector<ORB_SLAM3::Plane *> allPlanes = pAtlas->GetAllPlanes();
        std::vector<ORB_SLAM3::Plane *> wallPlanes;
        std::vector<ORB_SLAM3::Plane *> doorPlanes;
        for (const auto &plane : allPlanes)
        {
            if (plane->isBad())
                continue;
            if (plane->getPlaneType() == ORB_SLAM3::Plane::planeVariant::WALL)
                wallPlanes.push_back(plane);
            else if (plane->getPlaneType() == ORB_SLAM3::Plane::planeVariant::DOOR)
                doorPlanes.push_back(plane);
        }

        // Procedure#1 - Detecting closed doors (blocked passages)
        // Detect door-like planes that are coplanar with a wall and surrounded by its points
        for (const auto &door : doorPlanes)
        {
            // Skip if the door is not fully observed or does not have the dimensions of a door
            PlaneExtent doorExtent;
            if (!isValidDoorPlane(door, groundEq, doorExtent, true))
                continue;

            // Skip if there is no wall containing the door
            ORB_SLAM3::Plane *wall = getSupportingWall(door, doorExtent, wallPlanes, groundEq);
            if (wall == nullptr)
            {
                mPassageRejections["door: no supporting wall"]++;
                continue;
            }

            // Otherwise, it is a valid closed door connected to the wall
            registerPassageEvidence(pAtlas, door, wall, nullptr, groundEq);
        }

        // Procedure#2 - Detecting open passages by checking if trajectory crosses the wall plane
        // through an opening of the wall (a true wall would prevent the motion across it)
        for (const auto &wall : wallPlanes)
        {
            const Eigen::Vector4d wallEq = getVerticalPlaneEquation(wall, groundEq);
            std::vector<WallCrossing> crossings = getWallCrossings(wallEq, allKFs);

            for (const auto &crossing : crossings)
            {
                // Skip if the wall is solid at the crossing point or if there is no wall around it
                PlaneExtent opening;
                if (!validateWallOpening(wall, wallEq, groundEq, crossing.point, opening))
                    continue;

                // If there is a door next to the opening, then it is an open doorway
                // [Note] a nearby door only labels the passage, it never creates one
                const double openingCenterU = 0.5 * (opening.minU + opening.maxU);
                const Eigen::Vector3d openingCenter = composePlanePoint(wallEq, groundEq, crossing.point, openingCenterU,
                                                                        0.5 * sysParams->sem_seg.default_passage_height);
                ORB_SLAM3::Plane *potentialDoor = getOpeningDoor(doorPlanes, wallEq, groundEq, openingCenter,
                                                                 opening.maxU - opening.minU);

                registerPassageEvidence(pAtlas, potentialDoor, wall, &crossing, groundEq);
            }
        }

        // Promote the candidates with enough evidences to the map and discard the stale ones
        updatePassageCandidates(pAtlas, groundEq);

        // Print the rejection reasons (only if they changed since the last detection round)
        if (!mPassageRejections.empty() && mPassageRejections != mLastPassageRejections)
        {
            std::ostringstream oss;
            for (const auto &rejection : mPassageRejections)
                oss << rejection.first << " (" << rejection.second << ") ";
            std::cout << "[SemanticsManager] Rejected passage hypotheses: " << oss.str() << std::endl;
        }
        mLastPassageRejections = mPassageRejections;
    }

    void SemanticsManager::updatePassages(ORB_SLAM3::Atlas *pAtlas)
    {
        // Get the ground plane
        ORB_SLAM3::Plane *groundPlane = pAtlas->GetBiggestGroundPlane();
        if (groundPlane == nullptr)
            return;
        const Eigen::Vector4d groundEq = getUpwardGroundEquation(groundPlane, pAtlas->GetAllKeyFrames());

        // Get all passages and update their geometry from their evidences, so that they follow the optimized map
        std::vector<ORB_SLAM3::Passage *> allPassages = pAtlas->GetAllPassages();
        for (const auto &passage : allPassages)
        {
            // Remove the passage if its wall (or the door of a closed passage) is no longer valid
            ORB_SLAM3::Plane *wall = passage->getAssociateWalls().front();
            ORB_SLAM3::Plane *door = passage->getAssociateDoor();
            bool isWallInvalid = wall->isBad() || wall->getPlaneType() != ORB_SLAM3::Plane::planeVariant::WALL;
            bool isDoorInvalid = !passage->isPassable() &&
                                 (door == nullptr || door->isBad() || door->getPlaneType() != ORB_SLAM3::Plane::planeVariant::DOOR);
            if (isWallInvalid || isDoorInvalid)
            {
                std::cout << "[SemanticsManager] Removing Passage#" << passage->getId()
                          << " (its " << (isWallInvalid ? "wall" : "door") << " is no longer valid) ..." << std::endl;
                passage->getMap()->EraseMapPassage(passage);
                continue;
            }

            // Drop the door association if the door is no longer valid (the passage stays an open passage)
            if (door != nullptr && (door->isBad() || door->getPlaneType() != ORB_SLAM3::Plane::planeVariant::DOOR))
            {
                passage->setAssociateDoor(nullptr);
                passage->setPassageType(ORB_SLAM3::Passage::passageVariant::UNDEFINED);
            }

            // Update the geometry (keeps the previous geometry if the evidences are temporarily not available)
            bool isFullyBounded;
            if (computePassageGeometry(passage, groundEq, isFullyBounded))
                passage->setNumFailures(0);
            else
                passage->setNumFailures(passage->getNumFailures() + 1);
        }
    }

    Eigen::Vector4d SemanticsManager::getUpwardGroundEquation(Plane *groundPlane,
                                                              const std::vector<ORB_SLAM3::KeyFrame *> &keyFrames)
    {
        Eigen::Vector4d groundEq = groundPlane->getGlobalEquation().coeffs();
        groundEq /= groundEq.head<3>().norm();

        // The camera is above the ground, so most KeyFrames should be on the positive side of the plane
        int numAbove = 0, numBelow = 0;
        for (const auto &kf : keyFrames)
        {
            if (kf == nullptr || kf->isBad())
                continue;
            const Eigen::Vector3d posW = kf->GetPoseInverse().translation().cast<double>();
            if (groundEq.head<3>().dot(posW) + groundEq(3) > 0)
                numAbove++;
            else
                numBelow++;
        }

        if (numBelow > numAbove)
            groundEq = -groundEq;
        return groundEq;
    }

    Eigen::Vector4d SemanticsManager::getVerticalPlaneEquation(Plane *plane, const Eigen::Vector4d &groundEq)
    {
        Eigen::Vector4d planeEq = plane->getGlobalEquation().coeffs();
        planeEq /= planeEq.head<3>().norm();

        // Project the centroid on the (optimized) plane and remove the vertical tilt around it
        const Eigen::Vector3d centroid = plane->getCentroid().cast<double>();
        const Eigen::Vector3d pointOnPlane = centroid - (planeEq.head<3>().dot(centroid) + planeEq(3)) * planeEq.head<3>();
        return Utils::alignPlaneToVertical(planeEq, groundEq.head<3>(), pointOnPlane);
    }

    Eigen::Vector3d SemanticsManager::getHorizontalAxis(const Eigen::Vector4d &planeEq, const Eigen::Vector4d &groundEq)
    {
        return groundEq.head<3>().cross(planeEq.head<3>()).normalized();
    }

    Eigen::Vector3d SemanticsManager::composePlanePoint(const Eigen::Vector4d &planeEq, const Eigen::Vector4d &groundEq,
                                                        const Eigen::Vector3d &seedPoint, const double u, const double h)
    {
        // Variables
        const Eigen::Vector3d normal = planeEq.head<3>();
        const Eigen::Vector3d upAxis = groundEq.head<3>();
        const Eigen::Vector3d uAxis = getHorizontalAxis(planeEq, groundEq);

        // Project the seed on the plane, then move it along the plane (both axes are perpendicular to its normal)
        Eigen::Vector3d point = seedPoint - (normal.dot(seedPoint) + planeEq(3)) * normal;
        point += (u - uAxis.dot(point)) * uAxis;
        point += (h - (upAxis.dot(point) + groundEq(3))) * upAxis;
        return point;
    }

    pcl::PointCloud<pcl::PointXYZRGBA>::Ptr SemanticsManager::getCachedPlaneCloud(Plane *plane)
    {
        auto it = mPlaneCloudCache.find(plane->getId());
        if (it != mPlaneCloudCache.end())
            return it->second;

        pcl::PointCloud<pcl::PointXYZRGBA>::Ptr planeCloud = plane->getMapCloudsCopy();
        mPlaneCloudCache[plane->getId()] = planeCloud;
        return planeCloud;
    }

    bool SemanticsManager::computePlaneExtent(Plane *plane, const Eigen::Vector4d &planeEq,
                                              const Eigen::Vector4d &groundEq, PlaneExtent &extent)
    {
        // Variables
        const unsigned int minExtentPoints = 20;
        const double percentile = sysParams->sem_seg.passage_extent_percentile;
        const Eigen::Vector3d upAxis = groundEq.head<3>();
        const Eigen::Vector3d uAxis = getHorizontalAxis(planeEq, groundEq);

        pcl::PointCloud<pcl::PointXYZRGBA>::Ptr planeCloud = getCachedPlaneCloud(plane);
        if (planeCloud->points.size() < minExtentPoints)
            return false;

        // Express the points in the frame of the plane (horizontal position and height above the ground)
        std::vector<double> uValues, hValues;
        uValues.reserve(planeCloud->points.size());
        hValues.reserve(planeCloud->points.size());
        for (const auto &point : planeCloud->points)
        {
            const Eigen::Vector3d pointVec(point.x, point.y, point.z);
            uValues.push_back(uAxis.dot(pointVec));
            hValues.push_back(upAxis.dot(pointVec) + groundEq(3));
        }

        // Use percentiles instead of min/max to be robust to outliers
        extent.minU = Utils::computePercentile(uValues, percentile);
        extent.maxU = Utils::computePercentile(uValues, 1.0 - percentile);
        extent.minH = Utils::computePercentile(hValues, percentile);
        extent.maxH = Utils::computePercentile(hValues, 1.0 - percentile);
        return true;
    }

    bool SemanticsManager::isValidDoorPlane(Plane *doorPlane, const Eigen::Vector4d &groundEq, PlaneExtent &extent,
                                            const bool checkDimensions)
    {
        // Skip doors observed in only a few KeyFrames (likely to be segmentation noise)
        if (doorPlane->isBad() || doorPlane->getNumObservations() < sysParams->sem_seg.min_door_observations)
        {
            mPassageRejections["door: few observations"]++;
            return false;
        }

        // Skip doors that are not vertical (same heuristic as for the walls)
        Eigen::Vector4d doorEq = doorPlane->getGlobalEquation().coeffs();
        doorEq /= doorEq.head<3>().norm();
        if (std::abs(doorEq.head<3>().dot(groundEq.head<3>())) > sysParams->sem_seg.max_tilt_wall)
        {
            mPassageRejections["door: tilted"]++;
            return false;
        }

        if (!computePlaneExtent(doorPlane, getVerticalPlaneEquation(doorPlane, groundEq), groundEq, extent))
            return false;

        if (!checkDimensions)
            return true;

        // Check the dimensions (partially observed doors are skipped until they are fully observed)
        const double doorWidth = extent.maxU - extent.minU;
        if (doorWidth < sysParams->sem_seg.min_door_width || doorWidth > sysParams->sem_seg.max_door_width)
        {
            mPassageRejections["door: width"]++;
            return false;
        }

        // Doors should start from the ground (rejects posters, cabinets, etc.)
        if (extent.minH > sysParams->sem_seg.max_door_floor_gap)
        {
            mPassageRejections["door: above ground"]++;
            return false;
        }

        if (extent.maxH < sysParams->sem_seg.min_door_height || extent.maxH > sysParams->sem_seg.max_door_height)
        {
            mPassageRejections["door: height"]++;
            return false;
        }

        return true;
    }

    Plane *SemanticsManager::getSupportingWall(Plane *doorPlane, const PlaneExtent &doorExtent,
                                               const std::vector<Plane *> &wallPlanes, const Eigen::Vector4d &groundEq)
    {
        // Variables
        const unsigned int minSupportPoints = 10;
        const Eigen::Vector3d upAxis = groundEq.head<3>();
        const double maxWallDistance = sysParams->sem_seg.max_wall_door_distance;
        const double maxSupportDistance = sysParams->sem_seg.max_passage_door_distance;
        const double cosMaxAngle = std::cos(sysParams->sem_seg.max_wall_door_angle * Utils::DEG_TO_RAD);

        // Get the center of the door (its bottom is snapped to the ground)
        const Eigen::Vector4d doorEq = getVerticalPlaneEquation(doorPlane, groundEq);
        const double halfDoorWidth = 0.5 * (doorExtent.maxU - doorExtent.minU);
        const Eigen::Vector3d doorCenter = composePlanePoint(doorEq, groundEq, doorPlane->getCentroid().cast<double>(),
                                                             0.5 * (doorExtent.minU + doorExtent.maxU), 0.5 * doorExtent.maxH);

        ORB_SLAM3::Plane *supportingWall = nullptr;
        double minDistance = maxWallDistance;
        for (const auto &wall : wallPlanes)
        {
            const Eigen::Vector4d wallEq = getVerticalPlaneEquation(wall, groundEq);

            // Skip if the door and wall are not parallel or not observed from the same side
            // [Note] door and wall surfaces seen from the same side have normals pointing the same direction
            if (doorEq.head<3>().dot(wallEq.head<3>()) < cosMaxAngle)
                continue;

            // Skip if the door center is not close to the wall plane
            const double distance = std::abs(wallEq.head<3>().dot(doorCenter) + wallEq(3));
            if (distance >= minDistance)
                continue;

            // Skip if there are no wall points next to the edges of the door
            // [Note] this rejects coplanar walls located elsewhere in the building
            const Eigen::Vector3d uAxis = getHorizontalAxis(wallEq, groundEq);
            const double doorCenterU = uAxis.dot(doorCenter);
            unsigned int numSupportPoints = 0;
            pcl::PointCloud<pcl::PointXYZRGBA>::Ptr wallCloud = getCachedPlaneCloud(wall);
            for (const auto &point : wallCloud->points)
            {
                const Eigen::Vector3d pointVec(point.x, point.y, point.z);
                if (std::abs(wallEq.head<3>().dot(pointVec) + wallEq(3)) > maxWallDistance)
                    continue;

                const double h = upAxis.dot(pointVec) + groundEq(3);
                if (h < sysParams->sem_seg.passage_gap_min_height || h > doorExtent.maxH)
                    continue;

                const double edgeDistance = std::abs(uAxis.dot(pointVec) - doorCenterU) - halfDoorWidth;
                if (edgeDistance > -sysParams->sem_seg.passage_gap_resolution && edgeDistance < maxSupportDistance)
                    numSupportPoints++;
            }
            if (numSupportPoints < minSupportPoints)
                continue;

            minDistance = distance;
            supportingWall = wall;
        }

        return supportingWall;
    }

    std::vector<SemanticsManager::WallCrossing> SemanticsManager::getWallCrossings(
        const Eigen::Vector4d &wallEq, const std::vector<ORB_SLAM3::KeyFrame *> &sortedKFs)
    {
        // Variables
        std::vector<WallCrossing> crossings;
        const Eigen::Vector3d wallNormal = wallEq.head<3>();
        const double cosMaxAngle = std::cos(sysParams->sem_seg.max_crossing_angle * Utils::DEG_TO_RAD);

        // Compute signed distances for every keyframe against this wall
        // [Note] all KeyFrames are kept (in order), so that only consecutive KeyFrames are compared
        std::vector<ORB_SLAM3::KeyFrame *> kfs;
        std::vector<Eigen::Vector3d> positions;
        std::vector<double> signedDists;
        for (auto *kf : sortedKFs)
        {
            if (!kf || kf->isBad())
                continue;
            const Eigen::Vector3d posW = kf->GetPoseInverse().translation().cast<double>();
            kfs.push_back(kf);
            positions.push_back(posW);
            signedDists.push_back(wallNormal.dot(posW) + wallEq(3));
        }

        // Track the side of the wall the camera is on, ignoring the KeyFrames inside the dead band,
        // so that noise around the wall plane (e.g., walking along it) is not considered as a crossing
        int lastSide = 0;
        int lastSideIdx = -1;
        const int n = static_cast<int>(kfs.size());
        for (int i = 0; i < n; ++i)
        {
            // Break the track on large jumps between consecutive KeyFrames (e.g., relocalization)
            if (i > 0 && (positions[i] - positions[i - 1]).norm() > sysParams->sem_seg.max_passage_kf_step)
                lastSide = 0;

            // KeyFrames far from the wall break the track
            const double absDist = std::abs(signedDists[i]);
            if (absDist > sysParams->sem_seg.max_kf_passage_distance)
            {
                lastSide = 0;
                continue;
            }

            // KeyFrames inside the dead band are not counted on either side
            if (absDist < sysParams->sem_seg.passage_side_margin)
                continue;

            const int side = signedDists[i] > 0 ? 1 : -1;
            if (lastSide != 0 && side != lastSide && (i - lastSideIdx) <= sysParams->sem_seg.passage_kf_window)
            {
                // Skip grazing motions (moving mostly parallel to the wall)
                const Eigen::Vector3d motion = positions[i] - positions[lastSideIdx];
                if (std::abs(motion.normalized().dot(wallNormal)) < cosMaxAngle)
                    mPassageRejections["crossing: grazing motion"]++;
                else
                {
                    // Find the consecutive pair of KeyFrames where the sign changes and compute the crossing point
                    for (int j = lastSideIdx; j < i; ++j)
                    {
                        const double dA = signedDists[j];
                        const double dB = signedDists[j + 1];
                        if (dA * dB > 0.0)
                            continue;

                        const double denom = dA - dB;
                        const double t = std::abs(denom) > 1e-6 ? dA / denom : 0.5;
                        crossings.push_back({kfs[j], kfs[j + 1], positions[j] + t * (positions[j + 1] - positions[j])});
                        break;
                    }
                }
            }

            lastSide = side;
            lastSideIdx = i;
        }

        return crossings;
    }

    bool SemanticsManager::validateWallOpening(Plane *wallPlane, const Eigen::Vector4d &wallEq,
                                               const Eigen::Vector4d &groundEq, const Eigen::Vector3d &crossingPoint,
                                               PlaneExtent &opening)
    {
        // Variables
        const Eigen::Vector3d upAxis = groundEq.head<3>();
        const Eigen::Vector3d uAxis = getHorizontalAxis(wallEq, groundEq);
        const double resolution = sysParams->sem_seg.passage_gap_resolution;
        const double searchRange = sysParams->sem_seg.max_passage_width;
        const double crossingU = uAxis.dot(crossingPoint);
        const int numBins = static_cast<int>(std::ceil(2.0 * searchRange / resolution));
        auto getBin = [&](double du)
        { return static_cast<int>(std::floor((du + searchRange) / resolution)); };

        // Build a horizontal histogram of the wall points around the crossing point (within the door height range)
        std::vector<int> bins(numBins, 0);
        pcl::PointCloud<pcl::PointXYZRGBA>::Ptr wallCloud = getCachedPlaneCloud(wallPlane);
        for (const auto &point : wallCloud->points)
        {
            const Eigen::Vector3d pointVec(point.x, point.y, point.z);
            if (std::abs(wallEq.head<3>().dot(pointVec) + wallEq(3)) > sysParams->sem_seg.max_wall_door_distance)
                continue;

            const double h = upAxis.dot(pointVec) + groundEq(3);
            if (h < sysParams->sem_seg.passage_gap_min_height || h > sysParams->sem_seg.passage_gap_max_height)
                continue;

            const int bin = getBin(uAxis.dot(pointVec) - crossingU);
            if (bin >= 0 && bin < numBins)
                bins[bin]++;
        }

        // A bin is occupied by the wall if it has a fraction of the typical (median) occupancy
        std::vector<double> nonEmptyBins;
        for (const auto &count : bins)
            if (count > 0)
                nonEmptyBins.push_back(count);
        if (nonEmptyBins.empty())
        {
            mPassageRejections["opening: no wall points"]++;
            return false;
        }
        const double occupancyThresh = std::max(3.0, sysParams->sem_seg.passage_gap_occupancy_ratio *
                                                         Utils::computePercentile(nonEmptyBins, 0.5));

        // The region around the crossing point should be free of wall points (one cannot walk through a wall)
        const int firstFreeBin = std::max(0, getBin(-sysParams->sem_seg.passage_gap_clearance));
        const int lastFreeBin = std::min(numBins - 1, getBin(sysParams->sem_seg.passage_gap_clearance));
        for (int b = firstFreeBin; b <= lastFreeBin; ++b)
            if (bins[b] >= occupancyThresh)
            {
                mPassageRejections["opening: solid wall at crossing"]++;
                return false;
            }

        // Search for the edges of the opening on both sides of the crossing point
        opening.minUBounded = false;
        opening.maxUBounded = false;
        for (int b = firstFreeBin - 1; b >= 0 && !opening.minUBounded; --b)
            if (bins[b] >= occupancyThresh)
            {
                opening.minU = crossingU + (b + 1) * resolution - searchRange;
                opening.minUBounded = true;
            }
        for (int b = lastFreeBin + 1; b < numBins && !opening.maxUBounded; ++b)
            if (bins[b] >= occupancyThresh)
            {
                opening.maxU = crossingU + b * resolution - searchRange;
                opening.maxUBounded = true;
            }

        // Skip if there is no wall around the crossing point (e.g., crossing beyond the end of a wall)
        if (!opening.minUBounded && !opening.maxUBounded)
        {
            mPassageRejections["opening: no supporting wall"]++;
            return false;
        }

        // Check the width if both edges are observed, otherwise use the default width next to the observed edge
        const double defaultWidth = sysParams->sem_seg.default_passage_width;
        const double clearance = sysParams->sem_seg.passage_gap_clearance;
        if (opening.minUBounded && opening.maxUBounded)
        {
            const double openingWidth = opening.maxU - opening.minU;
            if (openingWidth < sysParams->sem_seg.min_door_width || openingWidth > sysParams->sem_seg.max_passage_width)
            {
                mPassageRejections["opening: width"]++;
                return false;
            }
        }
        else if (opening.minUBounded)
            opening.maxU = std::max(opening.minU + defaultWidth, crossingU + clearance);
        else
            opening.minU = std::min(opening.maxU - defaultWidth, crossingU - clearance);

        opening.minH = 0.0;
        opening.maxH = sysParams->sem_seg.default_passage_height;
        return true;
    }

    Plane *SemanticsManager::getOpeningDoor(const std::vector<Plane *> &doorPlanes, const Eigen::Vector4d &wallEq,
                                            const Eigen::Vector4d &groundEq, const Eigen::Vector3d &openingCenter,
                                            const double openingWidth)
    {
        // Variables
        ORB_SLAM3::Plane *openingDoor = nullptr;
        const Eigen::Vector3d upAxis = groundEq.head<3>();
        double minDistance = 0.5 * openingWidth + sysParams->sem_seg.max_passage_door_distance;

        for (const auto &door : doorPlanes)
        {
            // The door can be partially observed (e.g., an open door leaf), so its dimensions are not checked
            PlaneExtent doorExtent;
            if (!isValidDoorPlane(door, groundEq, doorExtent, false))
                continue;

            const Eigen::Vector4d doorEq = getVerticalPlaneEquation(door, groundEq);
            const Eigen::Vector3d doorCenter = composePlanePoint(doorEq, groundEq, door->getCentroid().cast<double>(),
                                                                 0.5 * (doorExtent.minU + doorExtent.maxU),
                                                                 0.5 * (doorExtent.minH + doorExtent.maxH));

            // An open door leaf can be at most its width away from the wall
            if (std::abs(wallEq.head<3>().dot(doorCenter) + wallEq(3)) > sysParams->sem_seg.max_door_width)
                continue;

            // Check the horizontal distance between the door and the opening
            Eigen::Vector3d offset = doorCenter - openingCenter;
            offset -= upAxis.dot(offset) * upAxis;
            if (offset.norm() < minDistance)
            {
                minDistance = offset.norm();
                openingDoor = door;
            }
        }

        return openingDoor;
    }

    bool SemanticsManager::computePassageGeometry(ORB_SLAM3::Passage *passage, const Eigen::Vector4d &groundEq,
                                                  bool &isFullyBounded)
    {
        // Variables
        double width, height;
        Eigen::Vector4d planeEq;
        Eigen::Vector3d centroid;
        ORB_SLAM3::Plane *wall = passage->getAssociateWalls().front();
        ORB_SLAM3::Plane *door = passage->getAssociateDoor();

        if (wall == nullptr || wall->isBad())
            return false;

        if (!passage->isPassable())
        {
            // [Closed door] the passage is the door itself, with its bottom snapped to the ground
            PlaneExtent doorExtent;
            if (door == nullptr || !isValidDoorPlane(door, groundEq, doorExtent, true))
                return false;

            planeEq = getVerticalPlaneEquation(door, groundEq);
            width = doorExtent.maxU - doorExtent.minU;
            height = doorExtent.maxH;
            centroid = composePlanePoint(planeEq, groundEq, door->getCentroid().cast<double>(),
                                         0.5 * (doorExtent.minU + doorExtent.maxU), 0.5 * height);
            isFullyBounded = true;
        }
        else
        {
            // [Open passage] the passage is the wall opening, anchored to the (optimized) KeyFrames crossing it
            std::pair<ORB_SLAM3::KeyFrame *, ORB_SLAM3::KeyFrame *> anchors = passage->getAnchorKeyFrames();
            if (anchors.first == nullptr || anchors.second == nullptr || anchors.first->isBad() || anchors.second->isBad())
                return false;

            planeEq = getVerticalPlaneEquation(wall, groundEq);
            const Eigen::Vector3d posA = anchors.first->GetPoseInverse().translation().cast<double>();
            const Eigen::Vector3d posB = anchors.second->GetPoseInverse().translation().cast<double>();
            const double dA = planeEq.head<3>().dot(posA) + planeEq(3);
            const double dB = planeEq.head<3>().dot(posB) + planeEq(3);
            const double t = (dA * dB < 0.0) ? dA / (dA - dB) : 0.5;
            const Eigen::Vector3d crossingPoint = posA + t * (posB - posA);

            PlaneExtent opening;
            if (!validateWallOpening(wall, planeEq, groundEq, crossingPoint, opening))
                return false;

            // Use the height of the associated door if it is fully observed
            height = sysParams->sem_seg.default_passage_height;
            PlaneExtent doorExtent;
            if (door != nullptr && isValidDoorPlane(door, groundEq, doorExtent, true))
                height = doorExtent.maxH;

            width = opening.maxU - opening.minU;
            centroid = composePlanePoint(planeEq, groundEq, crossingPoint, 0.5 * (opening.minU + opening.maxU), 0.5 * height);
            isFullyBounded = opening.minUBounded && opening.maxUBounded;
        }

        // Update the passage
        passage->setWidth(width);
        passage->setHeight(height);
        passage->setCentroid(centroid.cast<float>());
        passage->setGlobalEquation(g2o::Plane3D(planeEq));
        passage->setVerticalAxis(groundEq.head<3>());
        return true;
    }

    ORB_SLAM3::Passage *SemanticsManager::findMatchingPassage(ORB_SLAM3::Passage *passage,
                                                              const std::vector<ORB_SLAM3::Passage *> &passages)
    {
        // Variables
        ORB_SLAM3::Passage *matchedPassage = nullptr;
        const Eigen::Vector3d upAxis = passage->getVerticalAxis();
        const Eigen::Vector3d centroid = passage->getCentroid().cast<double>();
        const Eigen::Vector3d normal = passage->getGlobalEquation().normal();
        const double cosMaxAngle = std::cos(sysParams->sem_seg.max_wall_door_angle * Utils::DEG_TO_RAD);
        double minDistance = sysParams->sem_seg.passage_centroid_distance_thresh;

        for (const auto &existingPassage : passages)
        {
            if (existingPassage == passage || existingPassage->getMap() != passage->getMap())
                continue;

            // Skip if the passages are not parallel
            // [Note] both sides of a wall (or a door) have opposite normals, so the absolute value is used
            if (std::abs(normal.dot(existingPassage->getGlobalEquation().normal())) < cosMaxAngle)
                continue;

            // Check based on the horizontal distance between the centroids of the passages
            Eigen::Vector3d offset = existingPassage->getCentroid().cast<double>() - centroid;
            offset -= upAxis.dot(offset) * upAxis;
            if (offset.norm() < minDistance)
            {
                minDistance = offset.norm();
                matchedPassage = existingPassage;
            }
        }

        return matchedPassage;
    }

    void SemanticsManager::registerPassageEvidence(ORB_SLAM3::Atlas *pAtlas, Plane *doorPlane, Plane *wallPlane,
                                                   const WallCrossing *crossing, const Eigen::Vector4d &groundEq)
    {
        // Create the passage hypothesis and compute its geometry
        const bool isOpenPassage = crossing != nullptr;
        ORB_SLAM3::Passage *newPassage = GeoSemHelpers::createPassageCandidate(pAtlas, doorPlane, wallPlane, isOpenPassage);
        if (isOpenPassage)
            newPassage->addCrossing(crossing->kfBefore, crossing->kfAfter);

        bool isFullyBounded;
        if (!computePassageGeometry(newPassage, groundEq, isFullyBounded))
        {
            delete newPassage;
            return;
        }

        // Check if the passage already exists in the map or among the candidates
        ORB_SLAM3::Passage *matchedPassage = findMatchingPassage(newPassage, pAtlas->GetAllPassages());
        if (matchedPassage == nullptr)
            matchedPassage = findMatchingPassage(newPassage, mPassageCandidates);

        // Otherwise, add it as a new candidate
        if (matchedPassage == nullptr)
        {
            newPassage->addEvidence();
            mPassageCandidates.push_back(newPassage);
            mSupportedPassages.insert(newPassage);
            return;
        }

        // Merge the hypothesis into the existing passage
        // closed doors give one evidence per detection round, open passages one evidence per distinct crossing
        bool isNewEvidence = mSupportedPassages.find(matchedPassage) == mSupportedPassages.end();
        if (isOpenPassage)
        {
            isNewEvidence = matchedPassage->addCrossing(crossing->kfBefore, crossing->kfAfter);

            // A crossing through a closed door means that the door has been opened
            matchedPassage->setPassable(true);
        }

        if (doorPlane != nullptr && matchedPassage->getAssociateDoor() == nullptr)
        {
            matchedPassage->setAssociateDoor(doorPlane);
            matchedPassage->setPassageType(ORB_SLAM3::Passage::passageVariant::DOORWAY);
        }

        if (isNewEvidence)
            matchedPassage->addEvidence();
        mSupportedPassages.insert(matchedPassage);
        delete newPassage;
    }

    void SemanticsManager::updatePassageCandidates(ORB_SLAM3::Atlas *pAtlas, const Eigen::Vector4d &groundEq)
    {
        std::vector<ORB_SLAM3::Passage *> remainingCandidates;
        for (const auto &candidate : mPassageCandidates)
        {
            // Count the detection rounds without supporting evidence
            bool isSupported = mSupportedPassages.find(candidate) != mSupportedPassages.end();
            candidate->setNumFailures(isSupported ? 0 : candidate->getNumFailures() + 1);

            // Discard the candidate if it is stale or if its wall is no longer valid
            ORB_SLAM3::Plane *wall = candidate->getAssociateWalls().front();
            bool isWallInvalid = wall->isBad() || wall->getPlaneType() != ORB_SLAM3::Plane::planeVariant::WALL;
            if (isWallInvalid || candidate->getMap() != pAtlas->GetCurrentMap() ||
                candidate->getNumFailures() > sysParams->sem_seg.max_passage_failures)
            {
                delete candidate;
                continue;
            }

            // Refresh the geometry of the candidate
            bool isFullyBounded = false;
            if (!computePassageGeometry(candidate, groundEq, isFullyBounded))
            {
                remainingCandidates.push_back(candidate);
                continue;
            }

            // Add the candidate to the map if it has enough evidences
            // open passages need a fully bounded opening or several crossings, closed doors several detection rounds
            bool isConfirmed;
            if (candidate->isPassable())
                isConfirmed = (isFullyBounded && candidate->getNumCrossings() >= 1) ||
                              candidate->getNumCrossings() >= sysParams->sem_seg.min_passage_crossings;
            else
                isConfirmed = candidate->getNumEvidences() >= sysParams->sem_seg.min_passage_evidences;

            if (isConfirmed)
                GeoSemHelpers::createMapPassage(pAtlas, candidate, mNextPassageId++);
            else
                remainingCandidates.push_back(candidate);
        }

        mPassageCandidates = remainingCandidates;
    }

    Eigen::Vector3f SemanticsManager::transformPlaneEqToGroundReference(const Eigen::Vector4d &planeEq)
    {
        // extract the rotation matrix from the transformation matrix
        Eigen::Matrix3f rotationMatrix = mPlanePoseMat.block<3, 3>(0, 0);

        // Compute the inverse transpose of the rotation matrix
        Eigen::Matrix3f inverseTransposeRotationMatrix = rotationMatrix.inverse().transpose();

        // Transform the coefficients of the plane equation
        Eigen::Vector3f transformedPlaneCoefficients = inverseTransposeRotationMatrix * planeEq.head<3>().cast<float>();
        transformedPlaneCoefficients.normalize();

        return transformedPlaneCoefficients;
    }

    float SemanticsManager::computeGroundPlaneHeight(Plane *groundPlane)
    {
        // transform the planeCloud according to the planePose
        pcl::PointCloud<pcl::PointXYZRGBA>::Ptr planeCloud = groundPlane->getMapClouds();
        pcl::PointCloud<pcl::PointXYZRGBA>::Ptr transformedCloud(new pcl::PointCloud<pcl::PointXYZRGBA>);
        pcl::transformPointCloud(*planeCloud, *transformedCloud, mPlanePoseMat);

        // get the median height of the plane
        std::vector<float> yVals;
        for (const auto &point : transformedCloud->points)
        {
            yVals.push_back(point.y);
        }
        size_t numPoint = yVals.size() / 2;
        std::partial_sort(yVals.begin(), yVals.begin() + numPoint, yVals.end(), std::greater<float>());
        return yVals[numPoint - 1];
    }

    Eigen::Matrix4f SemanticsManager::computePlaneToHorizontal(const Plane *plane)
    {
        // initialize the transformation with translation set to a zero vector
        Eigen::Isometry3d planePose;
        planePose.translation() = Eigen::Vector3d(0, 0, 0);

        // normalize the normal vector
        Eigen::Vector3d normal = plane->getGlobalEquation().coeffs().head<3>();

        // get the rotation from the ground plane to the plane with y-facing vertical downwards
        Eigen::Vector3d verticalAxis = Eigen::Vector3d(0, -1, 0);
        Eigen::Quaterniond q;
        q.setFromTwoVectors(normal, verticalAxis);
        planePose.linear() = q.toRotationMatrix();

        // form homogenous transformation matrix
        Eigen::Matrix4f planePoseMat = planePose.matrix().cast<float>();
        planePoseMat(3, 3) = 1.0;

        return planePoseMat;
    }

    void SemanticsManager::detectRoom_FreeSpaceCluster()
    {
        // Variables
        std::vector<ORB_SLAM3::Plane *> allWalls;

        // Get the skeleton clusters
        std::vector<std::vector<Eigen::Vector3d>> clusters = getLatestSkeletonCluster();

        // If there are no clusters, return
        if (clusters.empty())
            return;

        // Get all the mapped planes
        std::vector<ORB_SLAM3::Plane *> allPlanes = mpAtlas->GetAllPlanes();

        // Filter the planes to get only the walls
        for (const auto &plane : allPlanes)
            if (plane->getPlaneType() == ORB_SLAM3::Plane::planeVariant::WALL)
                allWalls.push_back(plane);

        // Find the walls within the threshold distance to the cluster points
        for (const auto &cluster : clusters)
        {
            // If the cluster is empty, continue to the next cluster
            if (cluster.empty())
                continue;

            // Initializations
            std::vector<ORB_SLAM3::Plane *> closestWalls;

            // Calculate the cluster centroid
            Eigen::Vector3d clusterCentroid = Utils::computeCentroidFromPoints(cluster);

            for (const auto &wall : allWalls)
            {
                int closeCount = 0;
                // Check the distance between the cluster centroid and the wall centroid
                const double centroidDistance = (wall->getCentroid().cast<double>() - clusterCentroid).norm();
                if (centroidDistance < sysParams->room_seg.cluster_centroid_wall_centroid_distance_thresh)
                {
                    // Check the minimum wall to all cluster points distance, and only add if that minimum is below the threshold
                    for (const auto &point : cluster)
                    {
                        const double distance = Utils::calculateDistancePointToPlane(wall->getGlobalEquation().coeffs(), point);
                        if (distance < sysParams->room_seg.cluster_point_wall_distance_thresh)
                            closeCount++;
                    }
                    // Require at least 30% of cluster points to be close to the wall
                    if (closeCount >= static_cast<int>(0.3 * cluster.size()))
                        closestWalls.push_back(wall);
                }
            }

            // Filter out closest walls with normals pointing away from the cluster
            closestWalls.erase(
                std::remove_if(closestWalls.begin(), closestWalls.end(),
                               [&](ORB_SLAM3::Plane *wall)
                               {
                                   // Plane normal from global equation
                                   Eigen::Vector3d normal = wall->getGlobalEquation().normal().cast<double>();
                                   // Direction from cluster centroid to wall centroid
                                   Eigen::Vector3d direction = (wall->getCentroid().cast<double>() - clusterCentroid).normalized();
                                   // Remove walls whose normal points away from the cluster centroid
                                   return normal.dot(direction) >= 0;
                               }),
                closestWalls.end());

            // Filter out closest walls that are already assigned to other rooms
            // Note: this is done by checking GetRoomWallPlaneById unordered-map in Atlas
            closestWalls.erase(
                std::remove_if(closestWalls.begin(), closestWalls.end(),
                               [&](ORB_SLAM3::Plane *wall)
                               {
                                   return mpAtlas->GetRoomWallPlaneById(wall->getId()) != nullptr;
                               }),
                closestWalls.end());

            // Remove duplicate walls
            std::sort(closestWalls.begin(), closestWalls.end());
            closestWalls.erase(std::unique(closestWalls.begin(), closestWalls.end()), closestWalls.end());

            // If no closestWalls found, continue to the next cluster
            if (closestWalls.empty())
                continue;

            // Create a new room candidate for the cluster
            ORB_SLAM3::Room *newRoom = GeoSemHelpers::createBlankRoomCandidate(mpAtlas, clusterCentroid);

            // Now, check if a room already exists in the map for this cluster
            ORB_SLAM3::Room *existedRoom = associateRooms(clusterCentroid, closestWalls);
            if (existedRoom == nullptr)
            {
                // Add the new room to the map
                mpAtlas->AddCandidateMapRoom(newRoom);
                std::cout
                    << "[SemMgr] New room candidate created: SE#" << newRoom->getId() << "..." << std::endl;
                // Set the new room as the existedRoom for further processing
                existedRoom = newRoom;
            }

            // Get the room's walls
            std::vector<ORB_SLAM3::Plane *> roomWalls = existedRoom->getWalls();

            // If the walls close to the cluster and facing the cluster are not already in the room, add them to the room
            for (const auto &wall : closestWalls)
            {
                // If the wall is not already in closestWalls, add it to the room
                if (std::find(roomWalls.begin(), roomWalls.end(), wall) == roomWalls.end())
                {
                    existedRoom->setWalls(wall);
                    // Keep track of the wall-to-room association in the Atlas
                    mpAtlas->AddRoomWallPlane(wall);
                }
            }

            // Check room layout
            // [Hint] the free-space based room detection creates ONLY rooms and not corridors, due to the lack of definition
            if (existedRoom->getRoomVariant() == Room::UNDEFINED)
            {
                // If less than 2 walls, keep it undefined
                if (roomWalls.size() >= 2)
                {
                    // Get pairs of facing planes
                    std::vector<std::pair<ORB_SLAM3::Plane *, ORB_SLAM3::Plane *>> facingWalls =
                        Utils::getFacingPlanes(roomWalls);
                    // If there is at least one pair of facing walls, classify as room
                    if (!facingWalls.empty())
                    {
                        existedRoom->setRoomVariant(ORB_SLAM3::Room::ROOM);
                        existedRoom->setName("Room#" + std::to_string(existedRoom->getId()));
                        std::cout << "[SemMgr] Structural Element #" << existedRoom->getId() << " got classified as a Room." << std::endl;
                    }
                }
            }

            /**
             * 🚧 [vS-Graphs v.1.5] Archived room/corridor classification based on wall count and perpendicularity
             */
            // if (facingWalls.size() == 1)
            // {
            //     existedRoom->setRoomVariant(ORB_SLAM3::Room::CORRIDOR);
            //     existedRoom->setName("Corridor#" + std::to_string(existedRoom->getId()));
            //     std::cout << "[SemMgr] Structural Element #" << existedRoom->getId() << " got classified as a Corridor." << std::endl;
            // }
            // else
            // {
            //     // Variables
            //     bool isRoom = false;

            //     // Iterate through each pair of facing walls
            //     for (size_t idx1 = 0; idx1 < facingWalls.size(); ++idx1)
            //     {
            //         for (size_t idx2 = idx1 + 1; idx2 < facingWalls.size(); ++idx2)
            //         {
            //             // Variables
            //             int perpCount = 0;

            //             // Get the walls
            //             ORB_SLAM3::Plane *wall1P1 = facingWalls[idx1].first;
            //             ORB_SLAM3::Plane *wall2P1 = facingWalls[idx1].second;
            //             ORB_SLAM3::Plane *wall1P2 = facingWalls[idx2].first;
            //             ORB_SLAM3::Plane *wall2P2 = facingWalls[idx2].second;

            //             // Check if wall pairs form a square, considering the perpendicularity threshold
            //             if (Utils::arePlanesPerpendicular(wall1P1, wall1P2))
            //                 perpCount++;
            //             if (Utils::arePlanesPerpendicular(wall1P1, wall2P2))
            //                 perpCount++;
            //             if (Utils::arePlanesPerpendicular(wall2P1, wall1P2))
            //                 perpCount++;
            //             if (Utils::arePlanesPerpendicular(wall2P1, wall2P2))
            //                 perpCount++;

            //             if (perpCount >= 2)
            //             {
            //                 isRoom = true;
            //                 break;
            //             }
            //         }
            //         if (isRoom)
            //             break;
            //     }

            //     // If the flag is true, it is a room
            //     if (isRoom)
            //     {
            //         existedRoom->setRoomVariant(ORB_SLAM3::Room::ROOM);
            //         existedRoom->setName("Room#" + std::to_string(existedRoom->getId()));
            //         std::cout << "[SemMgr] Structural Element #" << existedRoom->getId() << " got classified as a Room." << std::endl;
            //     }
            // }
        }
    }

    void SemanticsManager::detectRoom_GNN()
    {
        // [TODO] Needs to be implemented
    }

    void SemanticsManager::getUpdatedFloors()
    {
        // [TODO] The current version supports singe floor only.
        if (mpAtlas->GetAllFloors().size() < 1)
            // Create a new floor object
            GeoSemHelpers::createMapFloor(mpAtlas);
        else
        {
            // Update the existing floor object to cotain all rooms
            std::vector<ORB_SLAM3::Room *> allRooms = mpAtlas->GetAllRooms();

            // If the room is bad, remove it from the list
            allRooms.erase(
                std::remove_if(allRooms.begin(), allRooms.end(),
                               [](ORB_SLAM3::Room *room)
                               { return room->isBad(); }),
                allRooms.end());

            // Get the centroid of each room
            std::vector<Eigen::Vector3d> roomCentroids;
            for (auto &room : allRooms)
                // Add the centroid to the vector
                roomCentroids.push_back(room->getCentroid());

            // Set all the detected rooms to the floor (assuming single floor)
            for (auto &floor : mpAtlas->GetAllFloors())
            {
                // Connect all rooms to the floor
                floor->setRooms(allRooms);
                // Update the floor centroid
                floor->setCentroid(Utils::computeCentroidFromPoints(roomCentroids));
            }
        }
    }

    ORB_SLAM3::Room *SemanticsManager::associateRooms(const Eigen::Vector3d clusterCentroid,
                                                      const std::vector<ORB_SLAM3::Plane *> &wallList)
    {
        // Variables
        size_t maxMatches = 0;
        ORB_SLAM3::Room *bestMatch = nullptr;
        std::vector<ORB_SLAM3::Room *> potentialMatches;
        double distanceThresh = sysParams->room_seg.center_distance_thresh;

        // Get all the rooms in the map
        const auto &allRooms = mpAtlas->GetAllRooms();
        if (allRooms.empty())
            return nullptr;

        // Collect potential matches (rooms within threshold)
        for (const auto &mapRoom : allRooms)
        {
            // Calculate distance between centroids
            double distance = (clusterCentroid - mapRoom->getCentroid()).norm();
            // Check if the distance is within the threshold
            if (distance < distanceThresh)
                potentialMatches.push_back(mapRoom);
        }

        // Among potential matches, choose the one with most wall overlaps
        for (const auto &mapRoom : potentialMatches)
        {
            size_t matches = 0;
            // Get the walls of the map room
            std::vector<ORB_SLAM3::Plane *> mapRoomWalls = mapRoom->getWalls();

            if (mapRoomWalls.empty())
                continue;

            // Use a hash set for faster lookup
            std::unordered_set<int> wallIds;
            wallIds.reserve(mapRoomWalls.size());
            for (auto *wall : mapRoomWalls)
                wallIds.insert(wall->getId());

            // Wall matching
            for (auto *wall : wallList)
                if (wallIds.count(wall->getId()))
                    matches++;

            // Update the best match if the current room has more matches
            if (matches > maxMatches)
            {
                maxMatches = matches;
                bestMatch = mapRoom;
            }
        }

        // A minimum number of matches
        return (maxMatches > 0) ? bestMatch : nullptr;
    }

    void SemanticsManager::reAssociateRooms()
    {
        // Variables
        double distanceThresh = sysParams->room_seg.center_distance_thresh;
        auto allRooms = mpAtlas->GetAllRooms();

        // Loop over all rooms to find duplicates
        for (size_t i = 0; i < allRooms.size(); ++i)
        {
            ORB_SLAM3::Room *room1 = allRooms[i];
            if (!room1 || room1->isBad())
                continue;

            for (size_t j = i + 1; j < allRooms.size(); ++j)
            {
                ORB_SLAM3::Room *room2 = allRooms[j];
                if (!room2 || room2->isBad())
                    continue;

                double distance = (room1->getCentroid() - room2->getCentroid()).norm();
                if (distance < distanceThresh)
                {
                    // Take all walls from room2 that are not already in room1
                    for (auto *wall : room2->getWalls())
                    {
                        bool exists = false;
                        for (auto *w : room1->getWalls())
                        {
                            if (wall->getId() == w->getId())
                            {
                                exists = true;
                                break;
                            }
                        }
                        if (!exists)
                            room1->setWalls(wall);
                    }

                    // Merge room2 into room1
                    room2->setBad();
                    room1->setRoomVariant(ORB_SLAM3::Room::ROOM);
                    room1->setName("Room#" + std::to_string(room1->getId()));

                    std::cout << "[SemMgr] Merging Room #" << room2->getId()
                              << " into Room #" << room1->getId()
                              << " due to proximity." << std::endl;
                }
            }
        }
    }
}