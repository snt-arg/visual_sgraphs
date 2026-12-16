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

#ifndef GEOSEMHELPERS_H
#define GEOSEMHELPERS_H

#include "Atlas.h"
#include "Utils.h"

#include <iomanip>
#include <sstream>
#include <Eigen/Core>

namespace ORB_SLAM3
{
    class GeoSemHelpers
    {
    public:
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        /**
         * @brief Creates a new plane object to be added to the map
         * @param mpAtlas the current map in Atlas
         * @param pKF the address of the current keyframe
         * @param estimatedPlane the estimated plane
         * @param planeCloud the plane point cloud
         * @param semanticType the semantic type of the plane observation
         * @param confidence the confidence of the plane observation
         */
        static ORB_SLAM3::Plane *createMapPlane(Atlas *mpAtlas, ORB_SLAM3::KeyFrame *pKF, const g2o::Plane3D estimatedPlane,
                                                const pcl::PointCloud<pcl::PointXYZRGBA>::Ptr planeCloud,
                                                ORB_SLAM3::Plane::planeVariant semanticType = ORB_SLAM3::Plane::planeVariant::UNDEFINED,
                                                double confidence = 1.0);

        /**
         * @brief Updates the map plane
         * @param mpAtlas the current map in Atlas
         * @param pKF the current keyframe
         * @param estimatedPlane the estimated plane
         * @param planeCloud the plane point cloud
         * @param planeId the plane id
         * @param semanticType the semantic type of the plane observation
         * @param confidence the confidence of the plane observation
         */
        static void updateMapPlane(Atlas *mpAtlas, ORB_SLAM3::KeyFrame *pKF, const g2o::Plane3D estimatedPlane,
                                   pcl::PointCloud<pcl::PointXYZRGBA>::Ptr planeCloud, int planeId,
                                   ORB_SLAM3::Plane::planeVariant semanticType = ORB_SLAM3::Plane::planeVariant::UNDEFINED,
                                   double confidence = 1.0);

        /**
         * @brief Checks to see if the marker is attached to a doorway or not (e.g., a window)
         * and returns the name of it if exists (only valid for doors)
         * @param markerId the id of the marker
         * @param envDoorways the list of doorways in the environment
         */
        static std::pair<bool, std::string> checkIfMarkerIsDoorway(const int &markerId,
                                                                   std::vector<ORB_SLAM3::Room *> envRooms);

        /**
         * @brief Uses the detected markers to detect and map semantic objects, e.g., planes and doors
         * @param mpAtlas the current map in Atlas
         * @param pKF the current keyframe in which the detection took place
         * @param envRooms the list of rooms in the environment
         */
        static void markerSemanticAnalysis(Atlas *mpAtlas, ORB_SLAM3::KeyFrame *pKF,
                                           std::vector<ORB_SLAM3::Room *> envRooms);

        /**
         * @brief Creates a new marker object to be added to the map
         * @param mpAtlas the current map in Atlas
         * @param pKF the address of the current keyframe
         * @param visitedMarker the address of the visited marker
         */
        static Marker *createMapMarker(Atlas *mpAtlas, KeyFrame *pKF, const Marker *visitedMarker);

        /**
         * @brief Creates a new passage candidate (not yet added to the map)
         * @param mpAtlas the current map in Atlas
         * @param doorPlane the plane representing the door (nullptr if no door is associated)
         * @param wallPlane the plane representing the wall containing the passage
         * @param isOpenPassage whether the passage is open or closed (default: false, meaning closed passage)
         */
        static ORB_SLAM3::Passage *createPassageCandidate(ORB_SLAM3::Atlas *mpAtlas, ORB_SLAM3::Plane *doorPlane,
                                                          ORB_SLAM3::Plane *wallPlane, bool isOpenPassage = false);

        /**
         * @brief Adds a confirmed passage candidate to the map
         * @param mpAtlas the current map in Atlas
         * @param passage the passage candidate (with its geometry already computed)
         * @param passageId the identifier assigned to the passage
         */
        static void createMapPassage(ORB_SLAM3::Atlas *mpAtlas, ORB_SLAM3::Passage *passage, const int passageId);

        /**
         * @brief Creates a blank room object (undefined variant) to be added to the map
         * @param mpAtlas the current map in Atlas
         * @param centroid the centroid of the room (optional)
         */
        static ORB_SLAM3::Room *createBlankRoomCandidate(Atlas *mpAtlas,
                                                         Eigen::Vector3d centroid = Eigen::Vector3d::Zero());

        /**
         * @brief Chooses a ground plane from the Atlas to be associated with the room
         * @param mpAtlas the current map in Atlas
         * @param givenRoom the address of the detected room
         */
        static void associateGroundPlaneToRoom(Atlas *mpAtlas, ORB_SLAM3::Room *givenRoom);

        /**
         * @brief Counts the number of points in the ground plane that are within the walls of the room
         * @param roomWalls the vector of walls detected in the room
         * @param groundPlane the ground plane associated with the room
         */
        static size_t countGroundPlanePointsWithinWalls(std::vector<ORB_SLAM3::Plane *> &roomWalls, ORB_SLAM3::Plane *groundPlane);

        /**
         * @brief Creates a new floor object to be added to the map
         * @param mpAtlas the current map in Atlas
         */
        static void createMapFloor(ORB_SLAM3::Atlas *mpAtlas);
    };
}

#endif // GEOSEMHELPERS_H