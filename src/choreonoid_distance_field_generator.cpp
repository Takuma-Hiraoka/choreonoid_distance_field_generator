#include <choreonoid_distance_field_generator/choreonoid_distance_field_generator.h>

namespace choreonoid_distance_field_generator{
  void generateSDF(const cnoid::BodyPtr body,
		   std::shared_ptr<moveit_extensions::InterpolatedPropagationDistanceField> field) {
    std::vector<cnoid::BodyPtr> bodies{body};
    generateSDF(bodies, field);
  }

  void generateSDF(const std::vector<cnoid::BodyPtr>& bodies,
		   std::shared_ptr<moveit_extensions::InterpolatedPropagationDistanceField> field) {
    if (!field) {
      std::cerr << "[generateSDF] error!! please initialize distance field!!" << std::endl;
      return;
    }

    EigenSTL::vector_Vector3d vertices;
    for (int i=0; i<bodies.size(); i++) {
      for(int j=0;j<bodies[i]->numLinks();j++){
	std::vector<Eigen::Vector3f> vertices_ = ik_constraint2_distance_field::getSurfaceVertices(bodies[i]->link(j), 0.01);
	for(int k=0;k<vertices_.size();k++){
	  vertices.push_back(bodies[i]->link(j)->T() * vertices_[k].cast<double>());
	}
      }
    }
    field->addPointsToField(vertices);
  }

}
