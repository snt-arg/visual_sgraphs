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

#ifndef SEMANTICSMANAGER_H
#define SEMANTICSMANAGER_H

#include "Atlas.h"
#include "Utils.h"
#include "GeoSemHelpers.h"

#include <set>
#include <unordered_map>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/PCLPointCloud2.h>
#include <pcl/common/transforms.h>

namespace ORB_SLAM3
{
    class Atlas;

    class SemanticsManager
    {
    private:
        bool mGeoRuns;
        Atlas *mpAtlas;
        std::mutex mMutexNewRooms;
        Eigen::Matrix4f mPlanePoseMat; // The transformation matrix from ground plane to horizontal
        const uint8_t runInterval = 3; // The main Run() function runs every runInterval seconds

        // System parameters
        SystemParams *sysParams;

        // Passage detection
        int mNextPassageId = 0;                                                            // Identifier of the next passage added to the map
        std::vector<ORB_SLAM3::Passage *> mPassageCandidates;                              // Passages waiting for enough evidence to be added to the map
        std::set<ORB_SLAM3::Passage *> mSupportedPassages;                                 // Passages supported by an evidence in the current detection round
        std::unordered_map<int, pcl::PointCloud<pcl::PointXYZRGBA>::Ptr> mPlaneCloudCache; // Plane clouds copied once per detection round
        std::map<std::string, int> mPassageRejections, mLastPassageRejections;             // Rejection reasons of passage hypotheses (for tuning)

    public:
        /**
         * @brief Extent of a planar entity (door or wall opening) in the frame of its plane, where
         * u is the horizontal axis along the plane and h is the height above the ground plane
         */
        struct PlaneExtent
        {
            double minU = 0.0, maxU = 0.0;
            double minH = 0.0, maxH = 0.0;
            bool minUBounded = true, maxUBounded = true; // [wall openings] whether a wall edge was found on each side
        };

        /**
         * @brief A crossing of a wall plane by the camera trajectory
         */
        struct WallCrossing
        {
            ORB_SLAM3::KeyFrame *kfBefore; // the last KeyFrame before crossing the wall
            ORB_SLAM3::KeyFrame *kfAfter;  // the first KeyFrame after crossing the wall
            Eigen::Vector3d point;         // the crossing point on the wall plane
        };

        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
        SemanticsManager(Atlas *pAtlas);

        /**
         * @brief Gets the latest skeleton cluster acquired from voxblox
         */
        std::vector<std::vector<Eigen::Vector3d>> getLatestSkeletonCluster();

        /**
         * @brief Gets the latest detected room candidates from GNN-based room detection
         */
        std::vector<ORB_SLAM3::Room *> getLatestGNNRoomCandidates();

        /**
         * @brief Filters the wall planes to remove heavily tilted walls
         */
        void filterWallPlanes();

        /**
         * @brief Detects doors and doorways based on the detected planes and the mapped environment
         * @param pAtlas the Atlas containing the mapped environment
         */
        void detectDoorsAndDoorways(ORB_SLAM3::Atlas *pAtlas);

        /**
         * @brief Updates the passages in the map based on the detected doors and doorways
         * @param pAtlas the Atlas containing the mapped environment
         */
        void updatePassages(ORB_SLAM3::Atlas *pAtlas);

        /**
         * @brief Gets the ground plane equation with its normal pointing upwards (towards the KeyFrames)
         * @param groundPlane the main ground plane
         * @param keyFrames the KeyFrames of the map
         */
        Eigen::Vector4d getUpwardGroundEquation(Plane *groundPlane, const std::vector<ORB_SLAM3::KeyFrame *> &keyFrames);

        /**
         * @brief Gets the plane equation with its vertical tilt removed (perpendicular to the ground)
         * @param plane the plane
         * @param groundEq the upward ground plane equation
         */
        Eigen::Vector4d getVerticalPlaneEquation(Plane *plane, const Eigen::Vector4d &groundEq);

        /**
         * @brief Gets the horizontal axis lying on a vertical plane (u axis of the plane frame)
         * @param planeEq the vertical plane equation
         * @param groundEq the upward ground plane equation
         */
        Eigen::Vector3d getHorizontalAxis(const Eigen::Vector4d &planeEq, const Eigen::Vector4d &groundEq);

        /**
         * @brief Gets the point on a vertical plane at a given horizontal position and height above the ground
         * @param planeEq the vertical plane equation
         * @param groundEq the upward ground plane equation
         * @param seedPoint a point close to the plane, used as reference
         * @param u the horizontal position along the plane
         * @param h the height above the ground
         */
        Eigen::Vector3d composePlanePoint(const Eigen::Vector4d &planeEq, const Eigen::Vector4d &groundEq,
                                          const Eigen::Vector3d &seedPoint, const double u, const double h);

        /**
         * @brief Gets a copy of the plane cloud, copied only once per detection round
         * @param plane the plane
         */
        pcl::PointCloud<pcl::PointXYZRGBA>::Ptr getCachedPlaneCloud(Plane *plane);

        /**
         * @brief Computes the robust extent of a plane cloud in the frame of the plane
         * @param plane the plane
         * @param planeEq the vertical plane equation
         * @param groundEq the upward ground plane equation
         * @param extent the computed extent
         * @return true if the plane has enough points to compute the extent
         */
        bool computePlaneExtent(Plane *plane, const Eigen::Vector4d &planeEq, const Eigen::Vector4d &groundEq,
                                PlaneExtent &extent);

        /**
         * @brief Checks if a door plane is valid (observed enough, vertical, and with door-like dimensions)
         * @param doorPlane the door plane
         * @param groundEq the upward ground plane equation
         * @param extent the computed extent of the door
         * @param checkDimensions whether to check the dimensions of the door (false for partially observed doors)
         */
        bool isValidDoorPlane(Plane *doorPlane, const Eigen::Vector4d &groundEq, PlaneExtent &extent,
                              const bool checkDimensions);

        /**
         * @brief Gets the wall containing a closed door (coplanar and with wall points next to the door edges)
         * @param doorPlane the door plane
         * @param doorExtent the extent of the door
         * @param wallPlanes the wall planes of the map
         * @param groundEq the upward ground plane equation
         * @return the supporting wall, or nullptr if not found
         */
        Plane *getSupportingWall(Plane *doorPlane, const PlaneExtent &doorExtent,
                                 const std::vector<Plane *> &wallPlanes, const Eigen::Vector4d &groundEq);

        /**
         * @brief Gets the crossings of a wall plane by the camera trajectory
         * @param wallEq the vertical wall plane equation
         * @param sortedKFs the KeyFrames of the map sorted by their identifiers
         */
        std::vector<WallCrossing> getWallCrossings(const Eigen::Vector4d &wallEq,
                                                   const std::vector<ORB_SLAM3::KeyFrame *> &sortedKFs);

        /**
         * @brief Validates the opening of a wall around a crossing point (no wall points at the crossing)
         * and finds the edges of the opening along the wall
         * @param wallPlane the wall plane
         * @param wallEq the vertical wall plane equation
         * @param groundEq the upward ground plane equation
         * @param crossingPoint the crossing point on the wall plane
         * @param opening the extent of the opening
         */
        bool validateWallOpening(Plane *wallPlane, const Eigen::Vector4d &wallEq, const Eigen::Vector4d &groundEq,
                                 const Eigen::Vector3d &crossingPoint, PlaneExtent &opening);

        /**
         * @brief Gets the door next to a wall opening, if any
         * @param doorPlanes the door planes of the map
         * @param wallEq the vertical wall plane equation
         * @param groundEq the upward ground plane equation
         * @param openingCenter the center of the opening
         * @param openingWidth the width of the opening
         * @return the door plane, or nullptr if not found
         */
        Plane *getOpeningDoor(const std::vector<Plane *> &doorPlanes, const Eigen::Vector4d &wallEq,
                              const Eigen::Vector4d &groundEq, const Eigen::Vector3d &openingCenter,
                              const double openingWidth);

        /**
         * @brief Computes the geometry of a passage (centroid, plane, and dimensions) from its current evidences,
         * so that it follows the optimized KeyFrames and planes
         * @param passage the passage
         * @param groundEq the upward ground plane equation
         * @param isFullyBounded [out] whether the passage extent is bounded on both sides
         * @return true if the passage is still supported by the geometry
         */
        bool computePassageGeometry(ORB_SLAM3::Passage *passage, const Eigen::Vector4d &groundEq, bool &isFullyBounded);

        /**
         * @brief Gets an existing passage at the same place as the given passage
         * @param passage the given passage
         * @param passages the list of existing passages
         * @return the matching passage, or nullptr if not found
         */
        ORB_SLAM3::Passage *findMatchingPassage(ORB_SLAM3::Passage *passage, const std::vector<ORB_SLAM3::Passage *> &passages);

        /**
         * @brief Registers a passage hypothesis as an evidence of an existing passage or as a new candidate
         * @param pAtlas the Atlas containing the mapped environment
         * @param doorPlane the door plane (nullptr if no door is associated)
         * @param wallPlane the wall plane containing the passage
         * @param crossing the crossing of the wall (nullptr for closed doors)
         * @param groundEq the upward ground plane equation
         */
        void registerPassageEvidence(ORB_SLAM3::Atlas *pAtlas, Plane *doorPlane, Plane *wallPlane,
                                     const WallCrossing *crossing, const Eigen::Vector4d &groundEq);

        /**
         * @brief Promotes the passage candidates with enough evidences to the map and discards the stale ones
         * @param pAtlas the Atlas containing the mapped environment
         * @param groundEq the upward ground plane equation
         */
        void updatePassageCandidates(ORB_SLAM3::Atlas *pAtlas, const Eigen::Vector4d &groundEq);

        /**
         * @brief Filters the ground plane to remove points that are too far from the plane
         * @param groundPlane the main ground plane that is the reference
         */
        void filterGroundPlanes(Plane *groundPlane);

        /**
         * @brief Transforms the plane equation to the ground reference defined by mPlanePoseMat
         * @param planeEq the plane equation
         * @return the transformed plane equation
         */
        Eigen::Vector3f transformPlaneEqToGroundReference(const Eigen::Vector4d &planeEq);

        /**
         * @brief Gets the median height of a ground plane after transformation to referece by mPlanePoseMat
         * @param groundPlane the ground plane
         * @return the median height of the ground plane
         */
        float computeGroundPlaneHeight(Plane *groundPlane);

        /**
         * @brief Computes the transformation matrix from the ground plane to the horizontal (y-inverted)
         * @param plane the plane
         * @return the transformation matrix
         */
        Eigen::Matrix4f computePlaneToHorizontal(const Plane *plane);

        /**
         * @brief Checks for the existing of a room with particular walls close to a cluster.
         * It returns the address of the existing room if found, otherwise returns nullptr.
         * @param clusterCentroid the centroid of the cluster
         * @param wallList the list of walls to be checked
         */
        ORB_SLAM3::Room *associateRooms(const Eigen::Vector3d clusterCentroid,
                                        const std::vector<ORB_SLAM3::Plane *> &wallList);

        /**
         * @brief Re-associates rooms based on fixed time intervals to avoid duplicates
         */
        void reAssociateRooms();

        /**
         * @brief Processes the latest skeleton cluster to detect rooms based on free space clustering
         */
        void detectRoom_FreeSpaceCluster();

        /**
         * @brief Gets the rooms detected by the GNN module
         */
        void detectRoom_GNN();

        /**
         * @brief Gets the updated floors containing rooms and corridors
         */
        void getUpdatedFloors();

        // Running the thread
        void Run();
    };
}

#endif // SEMANTICSEG_H