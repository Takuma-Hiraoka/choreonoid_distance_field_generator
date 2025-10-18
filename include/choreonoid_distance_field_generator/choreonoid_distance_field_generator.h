#pragma once
#include <cnoid/Body>
#include <ik_constraint2_distance_field/ik_constraint2_distance_field.h>

namespace choreonoid_distance_field_generator{
  void generateSDF(const cnoid::BodyPtr bodies,
		   std::shared_ptr<moveit_extensions::InterpolatedPropagationDistanceField> field);
  void generateSDF(const std::vector<cnoid::BodyPtr>& bodies,
		   std::shared_ptr<moveit_extensions::InterpolatedPropagationDistanceField> field);
}
