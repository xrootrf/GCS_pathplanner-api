#include <pybind11/pybind11.h>
#include <pybind11/numpy.h>
#include <vector>
#include "mymath.hpp"

#include "MapPolygon.hpp"
#include "EnergyCalculator.h"
#include "algorithms.hpp"
#include "ShortestPathCalculator.hpp"
#include "mstsp_solver/SolverConfig.h"
#include "mstsp_solver/MstspSolver.h"
#include <yaml-cpp/yaml.h>
#include <iostream>
#include <fstream>
#include "SimpleLogger.h"
#include "utils.hpp"
#include <iomanip>




#define STRINGIFY(x) #x
#define MACRO_STRINGIFY(x) STRINGIFY(x)


namespace py = pybind11;

// Struct defining full algorithm config in one place
struct algorithm_config_t {
    energy_calculator_config_t energy_calculator_config;
    int number_of_rotations;
    bool points_in_lat_lon;
    std::pair<double, double> lat_lon_origin;
    std::string fly_zone_points_file;
    std::vector<std::string> no_fly_zone_points_files;
    int number_of_drones;
    double sweeping_step;
    decomposition_type_t decomposition_type;
    int min_sub_polygons_per_uav;
    std::pair<double, double> start_pos;

    int rotations_per_cell;
    int no_improvement_cycles_before_stop;
    double max_single_path_energy;
};

// mCpp function


/*!
 * Parse algorithm configuration from YAML object into algorithm_config_t object
 * @param config YAML node read from the configuration file
 */
algorithm_config_t parse_algorithm_config(const YAML::Node &config);

/*!
 * Check whether the algorithm configuration is valid (i.e. contains all the required fields and dependencies)
 */
bool algorithm_config_is_valid(const YAML::Node &config);

/*!
 * Generate paths with max energy not more than max_energy_bound. Number of produced paths is greater or equal to the number of UAVs
 * @tparam F callable type for generating paths with the specified number of uavs. (int) -> mstsp_solver::final_solution_t
 * @param max_energy_bound maximum energy of one path in Joules
 * @param n_uavs Number of uavs. There will be no less paths than this number
 * @param f Function that generates the specified number of paths
 * @return Solution to the problem
 */
template<typename F>
mstsp_solver::final_solution_t generate_with_constraints(double max_energy_bound, unsigned int n_uavs, F f);

/*!
 * Read points from CSV file into vector of points
 */
std::vector<point_t> read_points_from_csv(const std::string &filename);

/*!
 * Write points into a CSV file with two columns
 */
void write_polygon_into_csv(const std::vector<point_heading_t<double>> &path, const std::string &filename);

/*!
 * Solve the algorithm for the specific number of UAV flights
 * @param n_uavs Number of UAVs -- exact number of paths to be generated
 * @param algorithm_config Algorithm configuration
 * @param polygon Polygon to solve for
 * @param energy_calculator Initialized energy calculator for the specific UAV
 * @param shortest_path_calculator Initialized shorted path calculator
 * @param logger Logger to log output
 */
mstsp_solver::final_solution_t
solve_for_uavs(int n_uavs, const algorithm_config_t &algorithm_config,
               MapPolygon polygon,
               const EnergyCalculator &energy_calculator,
               const ShortestPathCalculator &shortest_path_calculator,
               std::shared_ptr<loggers::SimpleLogger> &logger);



template<typename F>
[[maybe_unused]] mstsp_solver::final_solution_t
generate_with_constraints(double max_energy_bound, unsigned int n_uavs, F f) {
    // Generate the initial solution that can be optimized after
    mstsp_solver::final_solution_t solution = f(n_uavs);
    if (solution.max_path_energy < max_energy_bound) {
        return solution;
    }

    auto current_n_uavs = n_uavs;
    int iteration = 0;
    while (solution.max_path_energy > max_energy_bound) {
        // Stop if too many iterations are already done. TODO: remove the hardcoded value from here
        if (++iteration > 10) {
            std::cout << "Could not generate paths to satisfy the upper bound on energy consumption..." << std::endl;
            return solution;
        }
        // if the energy consumption is divided well, this should be enough
        unsigned int updated_n_uavs = std::ceil(solution.path_energies_sum / max_energy_bound);

        // if the needed number of UAVs is estimated to be smaller than on previous step, make it larger
        if (updated_n_uavs <= current_n_uavs) {
            updated_n_uavs = current_n_uavs + 1;
        }
        current_n_uavs = updated_n_uavs;
        solution = f(current_n_uavs);
    }
    return solution;

}

std::vector<point_t> read_points_from_csv(const std::string &filename) {
    std::ifstream is(filename);

    if (!is.is_open()) {
        std::cerr << "Error opening file " << filename << std::endl;
        return {};
    }

    std::vector<point_t> points;

    // Read the CSV file line by line
    std::string line;
    while (std::getline(is, line)) {
        std::istringstream iss(line);
        std::string x_str, y_str;

        // Split the line into latitude and longitude
        if (std::getline(iss, x_str, ',') && std::getline(iss, y_str, ',')) {
            // Add the pair to the vector
            points.emplace_back(std::stod(x_str), std::stod(y_str));
        } else {
            std::cerr << "Error parsing line: " << line << std::endl;
        }
    }

    is.close();
    // Make sure that the first point is always the same as the last one
    if (not points.empty() and points[0] != points[points.size() - 1]) {
        points.push_back(points[0]);
    }
    return points;
}

void write_polygon_into_csv(const std::vector<point_heading_t<double>> &path, const std::string &filename) {
    std::ofstream of{filename};
    of << std::setprecision(10);
    for (const auto &p: path) {
        of << p.x << ", " << p.y << std::endl;
    }
    of.close();
}


bool algorithm_config_is_valid(const YAML::Node &config) {
    static const char *required_fields[] = {"battery_model", "best_speed_model", "drone_mass", "drone_area",
                                            "average_acceleration",
                                            "propeller_radius", "number_of_propellers", "allowed_path_deviation",
                                            "number_of_rotations", "points_in_lat_lon", "fly_zone_filename",
                                            "number_of_drones", "sweeping_step", "decomposition_method",
                                            "min_sub_polygons_per_uav", "start_x", "start_y", "rotations_per_cell",
                                            "no_improvement_cycles_before_stop", "max_single_path_energy"};
    for (const auto field: required_fields) {
        if (!config[field]) {
            std::cerr
                    << "Error: not all the required fields are present in the config file. Check the example configuration to see what you may have missed"
                    << std::endl;
            return false;
        }
    }

    auto battery_model_config = config["battery_model"];
    if (!battery_model_config["cell_capacity"] ||
        !battery_model_config["number_of_cells"] ||
        !battery_model_config["d0"] ||
        !battery_model_config["d1"] ||
        !battery_model_config["d2"] ||
        !battery_model_config["d2"]) {

        std::cerr << "Error: battery_model node does not contain all the required parameters" << std::endl;
        return false;
    }

    auto best_speed_model_config = config["best_speed_model"];
    if (!best_speed_model_config["c0"] ||
        !best_speed_model_config["c1"] ||
        !best_speed_model_config["c2"]) {

        std::cerr << "Error: best_speed_model node does not contain all the required parameters" << std::endl;
        return false;
    }

    if (config["points_in_lat_lon"].as<bool>()) {
        if (!config["latitude_origin"] ||
            !config["longitude_origin"]) {
            std::cerr << "Error: points_in_lat_lon is set to True, but no latitude and longitude origins are specified"
                      << std::endl;
            return false;
        }
    }

    if (config["decomposition_method"].as<int>() >= decomposition_type_t::DECOMPOSITION_TYPES_NUMBER) {
        std::cerr << "Error: invalid decomposition type" << std::endl;
        return false;
    }

    return true;
}

algorithm_config_t parse_algorithm_config(const YAML::Node &config) {
    algorithm_config_t algorithm_config;
    algorithm_config.energy_calculator_config.drone_mass = config["drone_mass"].as<double>();
    algorithm_config.energy_calculator_config.drone_area = config["drone_area"].as<double>();
    algorithm_config.energy_calculator_config.average_acceleration = config["average_acceleration"].as<double>();
    algorithm_config.energy_calculator_config.propeller_radius = config["propeller_radius"].as<double>();
    algorithm_config.energy_calculator_config.number_of_propellers = config["number_of_propellers"].as<int>();
    algorithm_config.energy_calculator_config.allowed_path_deviation = config["allowed_path_deviation"].as<double>();
    algorithm_config.number_of_rotations = config["number_of_rotations"].as<int>();

    auto battery_model_config = config["battery_model"];
    algorithm_config.energy_calculator_config.battery_model.cell_capacity = battery_model_config["cell_capacity"].as<double>();
    algorithm_config.energy_calculator_config.battery_model.number_of_cells = battery_model_config["number_of_cells"].as<int>();
    algorithm_config.energy_calculator_config.battery_model.d0 = battery_model_config["d0"].as<double>();
    algorithm_config.energy_calculator_config.battery_model.d1 = battery_model_config["d1"].as<double>();
    algorithm_config.energy_calculator_config.battery_model.d2 = battery_model_config["d2"].as<double>();
    algorithm_config.energy_calculator_config.battery_model.d3 = battery_model_config["d3"].as<double>();

    auto best_speed_model_config = config["best_speed_model"];
    algorithm_config.energy_calculator_config.best_speed_model.c0 = best_speed_model_config["c0"].as<double>();
    algorithm_config.energy_calculator_config.best_speed_model.c1 = best_speed_model_config["c1"].as<double>();
    algorithm_config.energy_calculator_config.best_speed_model.c2 = best_speed_model_config["c2"].as<double>();

    algorithm_config.points_in_lat_lon = config["points_in_lat_lon"].as<bool>();
    if (algorithm_config.points_in_lat_lon) {
        algorithm_config.lat_lon_origin = {config["latitude_origin"].as<double>(),
                                           config["longitude_origin"].as<double>()};
    }

    if (config["no_fly_zones_filenames"]) {
        for (const auto &node: config["no_fly_zones_filenames"]) {
            algorithm_config.no_fly_zone_points_files.emplace_back(node.as<std::string>());
        };
    }

    algorithm_config.fly_zone_points_file = config["fly_zone_filename"].as<std::string>();

    algorithm_config.number_of_drones = config["number_of_drones"].as<int>();
    algorithm_config.sweeping_step = config["sweeping_step"].as<int>();
    algorithm_config.decomposition_type = static_cast<decomposition_type_t>(config["decomposition_method"].as<int>());
    algorithm_config.min_sub_polygons_per_uav = config["min_sub_polygons_per_uav"].as<int>();

    algorithm_config.start_pos = {config["start_x"].as<double>(), config["start_y"].as<double>()};
    algorithm_config.rotations_per_cell = config["rotations_per_cell"].as<int>();
    algorithm_config.no_improvement_cycles_before_stop = config["no_improvement_cycles_before_stop"].as<int>();
    algorithm_config.max_single_path_energy = config["max_single_path_energy"].as<double>();

    return algorithm_config;
}

[[maybe_unused]] mstsp_solver::final_solution_t
solve_for_uavs(int n_uavs, const algorithm_config_t &algorithm_config,
               MapPolygon polygon,
               const EnergyCalculator &energy_calculator,
               const ShortestPathCalculator &shortest_path_calculator,
               std::shared_ptr<loggers::SimpleLogger> &logger) {
    auto init_polygon = polygon;

    auto best_initial_rotations = n_best_init_decomp_angles(polygon, algorithm_config.number_of_rotations,
                                                            algorithm_config.decomposition_type);

    std::cout << "Calculated best rotations: " << std::endl;
    for (const auto &rot: best_initial_rotations) {
        std::cout << rot << std::endl;
    }

    // Run algorithm for each rotation and save the best result
    double best_solution_cost = std::numeric_limits<double>::max();
    mstsp_solver::final_solution_t best_solution;
    for (const auto &rotation: best_initial_rotations) {
        // Decompose polygon using initial rotation
        polygon = init_polygon.rotated(rotation);
        std::vector<MapPolygon> polygons_decomposed;
        polygons_decomposed = trapezoidal_decomposition(polygon,
                                                        static_cast<decomposition_type_t>(algorithm_config.decomposition_type));

        std::cout << "Polygon decomposed. Decomposed polygons: " << std::endl;
        for (const auto &p: polygons_decomposed) {
            std::cout << "Decomposed sub polygon area: " << p.area() << std::endl;
        }

        // Divide large polygons into smaller ones to meet the constraint on the lowest number of sub polygons
        std::cout << "Dividing large polygons into smaller ones" << std::endl;
        std::vector<MapPolygon> polygons_divided;
        try {
            polygons_divided = split_into_number(polygons_decomposed,
                                                 static_cast<size_t>(n_uavs) *
                                                 algorithm_config.min_sub_polygons_per_uav);
        } catch (std::runtime_error &e) {
            std::cout << "ERROR while dividing polygon: " << e.what() << std::endl;
            return best_solution;
        }

        for (auto &p: polygons_divided) {
            p = p.rotated(-rotation);
        }
        polygons_decomposed = polygons_divided;
        std::cout << "Divided large polygons into smaller ones" << std::endl;

        // Create the configuration for MSTSP solver
        auto starting_point = algorithm_config.points_in_lat_lon ? gps_coordinates_to_meters(algorithm_config.start_pos,
                                                                                             algorithm_config.lat_lon_origin)
                                                                 :
                              algorithm_config.start_pos;
        mstsp_solver::SolverConfig solver_config{algorithm_config.rotations_per_cell, algorithm_config.sweeping_step,
                                                 starting_point,
                                                 static_cast<size_t>(n_uavs), 0,
                                                 0,
                                                 algorithm_config.no_improvement_cycles_before_stop};
        solver_config.wall_distance = algorithm_config.sweeping_step ; // /2 changed
        mstsp_solver::MstspSolver solver(solver_config, polygons_decomposed, energy_calculator,
                                         shortest_path_calculator);
        solver.set_logger(logger);

        auto solver_res = solver.solve();

        // Change the best solution if the current one is better
        if (solver_res.max_path_energy < best_solution_cost) {
            best_solution_cost = solver_res.max_path_energy;
            best_solution = solver_res;
            std::cout << "Best solution rotation: " << rotation / M_PI * 180 << std::endl;
        }
    }
    return best_solution;
}

std::vector<point_t> get_manual_points();
std::vector<point_t> get_manual_points() {

    const int num_points = 7;

    std::vector<point_t> points;
    double lats[num_points] = {49.36361728293048, 49.363644795106396, 49.36311332701619, 49.361721089206966, 49.36174641885421,49.36216391943504, 49.36208269052025};
    // std::string lats1[7] = {"49.36361728293048", "49.363644795106396", "49.36311332701619", "49.361721089206966", "49.36174641885421","49.36216391943504", "49.36208269052025"};

    double lons[num_points] = {14.259512480748565, 14.262028392804535, 14.264340456975372, 14.262008276236923, 14.26096489693013, 14.260030817640693, 14.259054158283146 };

    // std::string lons1[7] = {"14.259512480748565", "14.262028392804535", "14.264340456975372", "14.262008276236923", "14.26096489693013", "14.260030817640693", "14.259054158283146" };



    for(int i = 0; i < num_points; i++){
        // std::cout << lats[i] << "," << lons[i] << std::endl;
            // std::string x_str, y_str;
            // x_str = lats1[i];
            // y_str = lons1[i];        
            // points.emplace_back(std::stod(x_str), std::stod(y_str));
            points.emplace_back(lats[i], lons[i]);

    }

    // Make sure that the first point is always the same as the last one
    if (not points.empty() and points[0] != points[points.size() - 1]) {
        points.push_back(points[0]);
    }


    std::cout << "-------Manual points-------"<< std::endl;
    for (const auto &p: points) {
            std::cout << p.first << ", " << p.second << std::endl;
        }
    

    return points;


}

void create_error_file();
void create_error_file() {
    std::ofstream MyFile("error");
    // Write to the file
    MyFile << "Error";

    // Close the file
    MyFile.close();



}















struct Drone {
    Drone(const std::string &name) : name(name) { }
    void setName(const std::string &name_) { name = name_; }
    const std::string &getName() const { return name; }

    std::string name;
};










py::array_t<double> mCpp(int num_drones, double sweeping_step, py::array xs, double start_x, double start_y, std::string congigFile, const py::list no_fly_files);



py::array_t<double> mCpp(int num_drones,  double sweeping_step, py::array xs, double start_x, double start_y, std::string configFile, const py::list no_fly_files) {

    bool isvVerbose = false;
    
    //std::cout << "Config files: " << configFile << std::endl;

    int k1 = 0;

    for(auto it = no_fly_files.begin(); it != no_fly_files.end(); ++it)
        {

            std::cout << it->cast<std::string>() << std::endl;

            k1++;
        }

    if (isvVerbose){
        if(k1 == 0) {
            std::cout << "No no fly zones" << std::endl;
        }

        std::cout << "number of drones: " << num_drones << std::endl;
    }

    py::buffer_info xs_info = xs.request();
    auto xs_ptr = static_cast<double *>(xs_info.ptr);

    // py::buffer_info bs_info = bs.request();
    // auto bs_ptr = static_cast<double *>(bs_info.ptr);




    //std::cout << "Polygon array:" << std::endl;
    int r = xs_info.shape[0];
    int c = xs_info.shape[1];
    //std::cout << "size: " << r << ", " << c << std::endl;
    int n = 1;
    for (auto r: xs_info.shape) {
      n *= r;
    }
    for(int k1 = 0; k1 < r; k1++) {
        for(int k2 = 0; k2 < c; k2++) {
            std::cout << xs_ptr[k1*c + k2] << " ";
        }
        std::cout << std::endl;
    }

    // std::cout << "bs array:" << std::endl;
    // int r1 = bs_info.shape[0];
    // int c1 = bs_info.shape[1];
    // std::cout << "size: " << r1 << ", " << c1 << std::endl;

    // for(int k1 = 0; k1 < r1; k1++) {
    //     for(int k2 = 0; k2 < c1; k2++) {
    //         std::cout << bs_ptr[k1*c1 + k2] << " ";
    //     }
    //     std::cout << std::endl;
    // }







    YAML::Node algorithm_config_node = YAML::LoadFile(configFile);
    if (!algorithm_config_is_valid(algorithm_config_node)) {
        std::cerr << "Algorithm config is not complete. Exiting..." << std::endl;
        // return -1;
    }
    
    algorithm_config_t algorithm_config;
    try {
        algorithm_config = parse_algorithm_config(algorithm_config_node);
    } catch (const YAML::Exception &e) {
        std::cout << "Error while parsing YAML configuration file: " << e.what() << std::endl;
        // return -1;
    }



    std::vector<point_t> fly_zone;

   
    for(int k1 = 0; k1 < r; k1++) {
       
            // std::cout << xs_ptr[k1*c + k2] << " ";
            fly_zone.emplace_back(xs_ptr[k1*c + 1], xs_ptr[k1*c]);
        
        std::cout << std::endl;
    }

    // Make sure that the first point is always the same as the last one
    if (not fly_zone.empty() and fly_zone[0] != fly_zone[fly_zone.size() - 1]) {
        fly_zone.push_back(fly_zone[0]);
    }



    // auto fly_zone = get_manual_points();

    // double start_x = 49.36361728293048;
    // double start_y = 14.259512480748565;



    algorithm_config.number_of_drones = num_drones;
    algorithm_config.sweeping_step = sweeping_step;
    algorithm_config.start_pos = {start_x, start_y};
    if (algorithm_config.points_in_lat_lon) {
        algorithm_config.lat_lon_origin = {start_x,
                                           start_y};
    }

     if (fly_zone.empty()) {
        std::cout << "Error: fly zone points file is either empty or of wrong format" << std::endl;
        // return -1;
    }

    if(isvVerbose){

        std::cout << "Fly zone: " << std::endl;

        std::cout << "-------Input polygon--------" << std::endl;
        // std::cout << typeid(fly_zone).name() << '\n';


        for (const auto &p: fly_zone) {
            std::cout << p.first << ", " << p.second << std::endl;
        }   
    }

   
    // for(int kk=0; kk<num_nfzs; kk++){
    //     // nfz_size[kk] =  std::stod(start_pos[6+kk]);
    //     algorithm_config.no_fly_zone_points_files.emplace_back(start_pos[6+kk]);


    // }
    for(auto it = no_fly_files.begin(); it != no_fly_files.end(); ++it)
        {
            algorithm_config.no_fly_zone_points_files.emplace_back(it->cast<std::string>());

            // std::cout << it->cast<std::string>() << std::endl;

        }

    // bool pathCalcfailed = false;
    bool pathCalcSucss = true;
    

    std::vector<std::vector<point_t>> no_fly_zones;
    for (const auto &s: algorithm_config.no_fly_zone_points_files) {
        auto no_fly_zone = read_points_from_csv(s);
        if (no_fly_zone.empty()) {
            std::cout << "Error: no fly zone file " << s << " is either empty or of a wrong format" << std::endl;
            //return -1;
        }
        no_fly_zones.push_back(no_fly_zone);
    }

    // Create a logger to log everything directly into stdout
    auto shared_logger = std::make_shared<loggers::SimpleLogger>();
    EnergyCalculator energy_calculator{algorithm_config.energy_calculator_config, shared_logger};
    std::cout << "Energy calculator created. Optimal speed: " << energy_calculator.get_optimal_speed() << std::endl;

    // Initialize polygon and transform all the point into meters
    MapPolygon polygon;
    if (algorithm_config.points_in_lat_lon) {
        polygon = MapPolygon(fly_zone, no_fly_zones, algorithm_config.lat_lon_origin);
    } else {
        polygon = MapPolygon(fly_zone, no_fly_zones);
    }
    // Decompose the polygon
    ShortestPathCalculator shortest_path_calculator(polygon);

    std::cout << "algorithm_config.sweeping_step = " << algorithm_config.sweeping_step << std::endl;
    mstsp_solver::final_solution_t best_solution;
    try {
        auto f = [&](int n) {
            return solve_for_uavs(n, algorithm_config, polygon, energy_calculator, shortest_path_calculator,
                                  shared_logger);
        };
        best_solution = generate_with_constraints(algorithm_config.max_single_path_energy * 3600,
                                                  algorithm_config.number_of_drones, f);
    } catch (const polygon_decomposition_error &e) {
        std::cout << "Error while decomposing the polygon" << std::endl;
        create_error_file();
        // continue;
        // pathCalcfailed = true;
        pathCalcSucss = false;
        // return -1;
    } catch (const std::runtime_error &e) {
        std::cout << "Error while solving for polygons: " << e.what();
        create_error_file();
        // continue;
        // pathCalcfailed = true;
        pathCalcSucss = false;

        // return -1;
    }

    if(pathCalcSucss) {

    std::cout << "Writing output paths into files" << std::endl;
    auto best_paths = best_solution.paths;

    // If initial paths were read in lat_lon coordinates, write the output paths in the same way
    if (algorithm_config.points_in_lat_lon) {
        for (auto &path: best_paths) {
            for (auto &p: path) {
                auto lat_lon_p = meters_to_gps_coordinates({p.x, p.y}, algorithm_config.lat_lon_origin);
                p.x = lat_lon_p.first;
                p.y = lat_lon_p.second;
            }}
    }



    int tot_l = 0;
    for (size_t i = 0; i < best_paths.size(); ++i) {
        write_polygon_into_csv(best_paths[i], "path_" + std::to_string(i) + ".csv");

        //std::cout << ">>>>>>>>>>>>>>>> path_" + std::to_string(i) << " <<<<<<<<<<<<<<<<<<<<<<<<<<<" << std::endl;

        for (const auto &p: best_paths[i]) {
            if (isvVerbose){
            std::cout << p.x << ", " << p.y << std::endl;}
            tot_l ++;
            // ptr_paths[k1*c + k2]
        }




    }

    int num_paths = best_paths.size();


    //std::cout << "Number 0f paths: " << best_paths.size() << std::endl;
    py::array_t<double> paths = py::array_t<double>({tot_l + num_paths, 2});
    py::buffer_info info_path = paths.request();
    auto ptr_paths = static_cast<double *>(info_path.ptr);


    int k1 = 0;
    for (size_t i = 0; i < best_paths.size(); ++i) {

        ptr_paths[k1*c] = 0.0;
        ptr_paths[k1*c+1] = 0.0;
        k1++;

        for (const auto &p: best_paths[i]) {
            if (isvVerbose) {
            std::cout << p.x << ", " << p.y << std::endl;}
            ptr_paths[k1*c] = p.x;
            ptr_paths[k1*c+1] = p.y;
            k1++;

        }





    }

    return paths;






    }



    










    // for(int k1 = 0; k1 < r; k1++) {
    //     for(int k2 = 0; k2 < c; k2++) {
    //         ptr_paths[k1*c + k2] = xs_ptr[k1*c + k2];
    //         //std::cout << xs_ptr[k1*c + k2] << " ";
    //     }
    //     std::cout << std::endl;
    // }

    return xs;


}



py::array_t<double> Cpp_nfz(double sweeping_step, py::array xs, double start_x, double start_y, double angle, bool start_up, const py::list no_fly_files);

py::array_t<double> Cpp_nfz(double sweeping_step, py::array xs, double start_x, double start_y, double angle, bool start_up, const py::list no_fly_files) {

    bool isVerbose = false;
    

    int k1 = 0;

    for(auto it = no_fly_files.begin(); it != no_fly_files.end(); ++it)
        {


            k1++;
        }

    if(isVerbose){

        if(k1 == 0) {
            std::cout << "No no fly zones" << std::endl;
        }

    }


    py::buffer_info xs_info = xs.request();
    auto xs_ptr = static_cast<double *>(xs_info.ptr);

    int r = xs_info.shape[0];
    int c = xs_info.shape[1];
    if(isVerbose){
        std::cout << "Polygon array:" << std::endl;

        std::cout << "size: " << r << ", " << c << std::endl;}
    int n = 1;
    for (auto r: xs_info.shape) {
      n *= r;
    }

    if(isVerbose){
        for(int k1 = 0; k1 < r; k1++) {
            for(int k2 = 0; k2 < c; k2++) {
                std::cout << xs_ptr[k1*c + k2] << " ";
            }
            std::cout << std::endl;
        }}








    std::vector<point_t> fly_zone;

   
    for(int k1 = 0; k1 < r; k1++) {
       
            fly_zone.emplace_back(xs_ptr[k1*c + 1], xs_ptr[k1*c]);
        
    }

    // Make sure that the first point is always the same as the last one
    if (not fly_zone.empty() and fly_zone[0] != fly_zone[fly_zone.size() - 1]) {
        fly_zone.push_back(fly_zone[0]);
    }


    point_t lat_lon_origin = {start_x,start_y };
    bool points_in_lat_lon = true;



     if (fly_zone.empty()) {
        std::cout << "Error: fly zone points file is either empty or of wrong format" << std::endl;
        // return -1;
    }

    if(isVerbose){

        std::cout << "Fly zone: " << std::endl;
        std::cout << "-------Input polygon--------" << std::endl;
        // std::cout << typeid(fly_zone).name() << '\n';


        for (const auto &p: fly_zone) {
            std::cout << p.first << ", " << p.second << std::endl;
        }
    }

    std::vector<std::string> no_fly_zone_points_files;


    for(auto it = no_fly_files.begin(); it != no_fly_files.end(); ++it)
        {
            no_fly_zone_points_files.emplace_back(it->cast<std::string>());

            // std::cout << it->cast<std::string>() << std::endl;

        }


    

    std::vector<std::vector<point_t>> no_fly_zones;
    for (const auto &s: no_fly_zone_points_files) {
        auto no_fly_zone = read_points_from_csv(s);
        if (no_fly_zone.empty()) {
            std::cout << "Error: no fly zone file " << s << " is either empty or of a wrong format" << std::endl;
            //return -1;
        }
        no_fly_zones.push_back(no_fly_zone);
        std::cout << "no fly zone file : " << s << std::endl;
        for (const auto &p: no_fly_zone) {
            std::cout << p.first << ", " << p.second << std::endl;
        }

    }


    // Initialize polygon and transform all the point into meters
    MapPolygon polygon;
    if (points_in_lat_lon) {
        polygon = MapPolygon(fly_zone, no_fly_zones, lat_lon_origin);
    } else {
        polygon = MapPolygon(fly_zone, no_fly_zones);
    }


    // double angle = 0;
    double wall_distance = sweeping_step ; // /2 changed 
    // bool start_up = true;

    auto paths_pt = sweeping(polygon, angle, sweeping_step, wall_distance, start_up);

    
    // std::cout << "-------path points-------"<< std::endl;
    int p_tot = 0;
    for (const auto &p: paths_pt) {
            if(isVerbose){
                std::cout << p.first << ", " << p.second << std::endl;}
            p_tot++;
        }

   //std::cout << "Number 0f paths: " << best_paths.size() << std::endl;
    py::array_t<double> paths = py::array_t<double>({p_tot, 2});
    py::buffer_info info_path = paths.request();
    auto ptr_paths = static_cast<double *>(info_path.ptr);

    int kk1 = 0;


    for (const auto &p: paths_pt) {
        //std::cout << p.x << ", " << p.y << std::endl;
        auto lat_lon_p = meters_to_gps_coordinates({p.first, p.second}, lat_lon_origin);

        ptr_paths[kk1*c] = lat_lon_p.first;
        ptr_paths[kk1*c+1] = lat_lon_p.second;
        kk1++;

    }
    
    return paths;






    }



py::array_t<double> Cpp(double sweeping_step, py::array xs, double start_x, double start_y, double angle, bool start_up, std::string congigFile, const py::list no_fly_files);

py::array_t<double> Cpp(double sweeping_step, py::array xs, double start_x, double start_y, double angle, bool start_up, std::string configFile, const py::list no_fly_files) {

    bool isVerbose = false;
    
    //std::cout << "Config files: " << configFile << std::endl;

    int k1 = 0;

    for(auto it = no_fly_files.begin(); it != no_fly_files.end(); ++it)
        {

            // std::cout << it->cast<std::string>() << std::endl;

            k1++;
        }

    if(isVerbose){

        if(k1 == 0) {
            std::cout << "No no fly zones" << std::endl;
        }

    }






    // std::cout << "number of drones: " << num_drones << std::endl;

    py::buffer_info xs_info = xs.request();
    auto xs_ptr = static_cast<double *>(xs_info.ptr);

    int r = xs_info.shape[0];
    int c = xs_info.shape[1];
    if(isVerbose){
        std::cout << "Polygon array:" << std::endl;

        std::cout << "size: " << r << ", " << c << std::endl;}
    int n = 1;
    for (auto r: xs_info.shape) {
      n *= r;
    }

    if(isVerbose){
        for(int k1 = 0; k1 < r; k1++) {
            for(int k2 = 0; k2 < c; k2++) {
                std::cout << xs_ptr[k1*c + k2] << " ";
            }
            std::cout << std::endl;
        }}






    YAML::Node algorithm_config_node = YAML::LoadFile(configFile);
    if (!algorithm_config_is_valid(algorithm_config_node)) {
        std::cerr << "Algorithm config is not complete. Exiting..." << std::endl;
        // return -1;
    }
    
    algorithm_config_t algorithm_config;
    try {
        algorithm_config = parse_algorithm_config(algorithm_config_node);
    } catch (const YAML::Exception &e) {
        std::cout << "Error while parsing YAML configuration file: " << e.what() << std::endl;
        // return -1;
    }



    std::vector<point_t> fly_zone;

   
    for(int k1 = 0; k1 < r; k1++) {
       
            // std::cout << xs_ptr[k1*c + k2] << " ";
            fly_zone.emplace_back(xs_ptr[k1*c + 1], xs_ptr[k1*c]);
        
        //std::cout << std::endl;
    }

    // Make sure that the first point is always the same as the last one
    if (not fly_zone.empty() and fly_zone[0] != fly_zone[fly_zone.size() - 1]) {
        fly_zone.push_back(fly_zone[0]);
    }



    // auto fly_zone = get_manual_points();

    // double start_x = 49.36361728293048;
    // double start_y = 14.259512480748565;



    // algorithm_config.number_of_drones = num_drones;
    algorithm_config.sweeping_step = sweeping_step;
    algorithm_config.start_pos = {start_x, start_y};
    if (algorithm_config.points_in_lat_lon) {
        algorithm_config.lat_lon_origin = {start_x,
                                           start_y};
    }

     if (fly_zone.empty()) {
        std::cout << "Error: fly zone points file is either empty or of wrong format" << std::endl;
        // return -1;
    }

    if(isVerbose){

        std::cout << "Fly zone: " << std::endl;
        std::cout << "-------Input polygon--------" << std::endl;
        // std::cout << typeid(fly_zone).name() << '\n';


        for (const auto &p: fly_zone) {
            std::cout << p.first << ", " << p.second << std::endl;
        }
    }

    for(auto it = no_fly_files.begin(); it != no_fly_files.end(); ++it)
        {
            algorithm_config.no_fly_zone_points_files.emplace_back(it->cast<std::string>());

            // std::cout << it->cast<std::string>() << std::endl;

        }


    // bool pathCalcfailed = false;
    // bool pathCalcSucss = true;
    

    std::vector<std::vector<point_t>> no_fly_zones;
    for (const auto &s: algorithm_config.no_fly_zone_points_files) {
        auto no_fly_zone = read_points_from_csv(s);
        if (no_fly_zone.empty()) {
            std::cout << "Error: no fly zone file " << s << " is either empty or of a wrong format" << std::endl;
            //return -1;
        }
        no_fly_zones.push_back(no_fly_zone);
    }

    // Create a logger to log everything directly into stdout
    auto shared_logger = std::make_shared<loggers::SimpleLogger>();
    //EnergyCalculator energy_calculator{algorithm_config.energy_calculator_config, shared_logger};
    //std::cout << "Energy calculator created. Optimal speed: " << energy_calculator.get_optimal_speed() << std::endl;

    // Initialize polygon and transform all the point into meters
    MapPolygon polygon;
    if (algorithm_config.points_in_lat_lon) {
        polygon = MapPolygon(fly_zone, no_fly_zones, algorithm_config.lat_lon_origin);
    } else {
        polygon = MapPolygon(fly_zone, no_fly_zones);
    }


    // double angle = 0;
    double wall_distance = sweeping_step ; // /2 changed
    // bool start_up = true;

    auto paths_pt = sweeping(polygon, angle, sweeping_step, wall_distance, start_up);

    
    // std::cout << "-------path points-------"<< std::endl;
    int p_tot = 0;
    for (const auto &p: paths_pt) {
            if(isVerbose){
                std::cout << p.first << ", " << p.second << std::endl;}
            p_tot++;
        }

   //std::cout << "Number 0f paths: " << best_paths.size() << std::endl;
    py::array_t<double> paths = py::array_t<double>({p_tot, 2});
    py::buffer_info info_path = paths.request();
    auto ptr_paths = static_cast<double *>(info_path.ptr);

    int kk1 = 0;


    for (const auto &p: paths_pt) {
        //std::cout << p.x << ", " << p.y << std::endl;
        auto lat_lon_p = meters_to_gps_coordinates({p.first, p.second}, algorithm_config.lat_lon_origin);

        ptr_paths[kk1*c] = lat_lon_p.first;
        ptr_paths[kk1*c+1] = lat_lon_p.second;
        kk1++;

    }
    
    return paths;






    }


py::array_t<double> correct_lines(py::array xs, const py::list originLst);

py::array_t<double> correct_lines(py::array xs, const py::list originLst) {

    bool isVerbose = false;
    
    //std::cout << "Config files: " << configFile << std::endl;

    // int k1 = 0;

    point_t origin;


    int k3 = 0;
    for(auto it = originLst.begin(); it != originLst.end(); ++it)
    {
        if(k3 == 0) { origin.first = it->cast<double>();}
        if(k3 == 1) { origin.second = it->cast<double>();}
        k3++;
    }






    // std::cout << "number of drones: " << num_drones << std::endl;

    py::buffer_info xs_info = xs.request();
    auto xs_ptr = static_cast<double *>(xs_info.ptr);

    int r = xs_info.shape[0];
    int c = xs_info.shape[1];
    if(isVerbose){
        std::cout << "Polygon array:" << std::endl;

        std::cout << "size: " << r << ", " << c << std::endl;}
    int n = 1;
    for (auto r: xs_info.shape) {
      n *= r;
    }

    if(isVerbose){
        for(int k1 = 0; k1 < r; k1++) {
            for(int k2 = 0; k2 < c; k2++) {
                std::cout << xs_ptr[k1*c + k2] << " ";
            }
            std::cout << std::endl;
        }}




    std::vector<point_t> paths_pt;
    point_t pt_gps;
    point_t tmp;

    for(int k1 = 0; k1 < r; k1++) {
       
            // std::cout << xs_ptr[k1*c + k2] << " ";
            tmp.first = xs_ptr[k1*c];
            tmp.second = xs_ptr[k1*c + 1];

            // pt_gps = gps_coordinates_to_meters(tmp, origin);

            paths_pt.emplace_back(tmp.first, tmp.second);
        
        //std::cout << std::endl;
    }

    std::vector<point_t> new_fly_zone{paths_pt[0]};
    for (size_t i = 1; i + 1 < paths_pt.size(); ++i) {
        if (std::abs(angle_between_vectors(paths_pt[i - 1], paths_pt[i],
                                           paths_pt[i + 1]) - M_PI) < 1e-4) {
            continue;
        }
        new_fly_zone.push_back(paths_pt[i]);
    }
    new_fly_zone.push_back(paths_pt.back());
    paths_pt = new_fly_zone;

    // // Make sure that the first point is always the same as the last one
    // if (not fly_zone.empty() and fly_zone[0] != fly_zone[fly_zone.size() - 1]) {
    //     fly_zone.push_back(fly_zone[0]);
    // }


    //  if (fly_zone.empty()) {
    //     std::cout << "Error: fly zone points file is either empty or of wrong format" << std::endl;
    //     // return -1;
    // }

    // if(isVerbose){

    //     std::cout << "Fly zone: " << std::endl;
    //     std::cout << "-------Input polygon--------" << std::endl;
    //     // std::cout << typeid(fly_zone).name() << '\n';


    //     for (const auto &p: fly_zone) {
    //         std::cout << p.first << ", " << p.second << std::endl;
    //     }
    // }

    // MapPolygon polygon;
    // if (algorithm_config.points_in_lat_lon) {
    //     polygon = MapPolygon(fly_zone, no_fly_zones, algorithm_config.lat_lon_origin);
    // } else {
    //     polygon = MapPolygon(fly_zone, no_fly_zones);
    // }


    // std::vector<point_t> paths_pt;

    
    // std::cout << "-------path points-------"<< std::endl;
    int p_tot = 0;
    for (const auto &p: paths_pt) {
            if(isVerbose){
                std::cout << p.first << ", " << p.second << std::endl;}
            p_tot++;
        }

   //std::cout << "Number 0f paths: " << best_paths.size() << std::endl;
    py::array_t<double> paths = py::array_t<double>({p_tot, 2});
    py::buffer_info info_path = paths.request();
    auto ptr_paths = static_cast<double *>(info_path.ptr);

    int kk1 = 0;


    for (const auto &p: paths_pt) {
        //std::cout << p.x << ", " << p.y << std::endl;
        // auto lat_lon_p = meters_to_gps_coordinates({p.first, p.second}, algorithm_config.lat_lon_origin);

        ptr_paths[kk1*c] = p.first;
        ptr_paths[kk1*c+1] = p.second;
        kk1++;

    }
    
    return paths;






    }




py::array_t<double> array_gps_to_meters(py::array xs, const py::list originLst);

py::array_t<double> array_gps_to_meters(py::array xs, const py::list originLst) {

    bool isVerbose = false;
    
    //std::cout << "Config files: " << configFile << std::endl;

    // int k1 = 0;

    point_t origin;


    int k3 = 0;
    for(auto it = originLst.begin(); it != originLst.end(); ++it)
    {
        if(k3 == 0) { origin.first = it->cast<double>();}
        if(k3 == 1) { origin.second = it->cast<double>();}
        k3++;
    }






    // std::cout << "number of drones: " << num_drones << std::endl;

    py::buffer_info xs_info = xs.request();
    auto xs_ptr = static_cast<double *>(xs_info.ptr);

    int r = xs_info.shape[0];
    int c = xs_info.shape[1];
    if(isVerbose){
        std::cout << "Polygon array:" << std::endl;

        std::cout << "size: " << r << ", " << c << std::endl;}
    int n = 1;
    for (auto r: xs_info.shape) {
      n *= r;
    }

    if(isVerbose){
        for(int k1 = 0; k1 < r; k1++) {
            for(int k2 = 0; k2 < c; k2++) {
                std::cout << xs_ptr[k1*c + k2] << " ";
            }
            std::cout << std::endl;
        }}




    std::vector<point_t> paths_pt;
    point_t pt_gps;
    point_t tmp;

    for(int k1 = 0; k1 < r; k1++) {
       
            // std::cout << xs_ptr[k1*c + k2] << " ";
            tmp.first = xs_ptr[k1*c + 1];
            tmp.second = xs_ptr[k1*c];

            pt_gps = gps_coordinates_to_meters(tmp, origin);

            paths_pt.emplace_back(pt_gps.first, pt_gps.second);
        
        //std::cout << std::endl;
    }

    // // Make sure that the first point is always the same as the last one
    // if (not fly_zone.empty() and fly_zone[0] != fly_zone[fly_zone.size() - 1]) {
    //     fly_zone.push_back(fly_zone[0]);
    // }


    //  if (fly_zone.empty()) {
    //     std::cout << "Error: fly zone points file is either empty or of wrong format" << std::endl;
    //     // return -1;
    // }

    // if(isVerbose){

    //     std::cout << "Fly zone: " << std::endl;
    //     std::cout << "-------Input polygon--------" << std::endl;
    //     // std::cout << typeid(fly_zone).name() << '\n';


    //     for (const auto &p: fly_zone) {
    //         std::cout << p.first << ", " << p.second << std::endl;
    //     }
    // }

    // MapPolygon polygon;
    // if (algorithm_config.points_in_lat_lon) {
    //     polygon = MapPolygon(fly_zone, no_fly_zones, algorithm_config.lat_lon_origin);
    // } else {
    //     polygon = MapPolygon(fly_zone, no_fly_zones);
    // }


    // std::vector<point_t> paths_pt;

    
    // std::cout << "-------path points-------"<< std::endl;
    int p_tot = 0;
    for (const auto &p: paths_pt) {
            if(isVerbose){
                std::cout << p.first << ", " << p.second << std::endl;}
            p_tot++;
        }

   //std::cout << "Number 0f paths: " << best_paths.size() << std::endl;
    py::array_t<double> paths = py::array_t<double>({p_tot, 2});
    py::buffer_info info_path = paths.request();
    auto ptr_paths = static_cast<double *>(info_path.ptr);

    int kk1 = 0;


    for (const auto &p: paths_pt) {
        //std::cout << p.x << ", " << p.y << std::endl;
        // auto lat_lon_p = meters_to_gps_coordinates({p.first, p.second}, algorithm_config.lat_lon_origin);

        ptr_paths[kk1*c] = p.first;
        ptr_paths[kk1*c+1] = p.second;
        kk1++;

    }
    
    return paths;






    }



py::array_t<double> array_meters_to_gps(py::array xs, const py::list originLst);

py::array_t<double> array_meters_to_gps(py::array xs, const py::list originLst) {


    bool isVerbose = false;
    

    point_t origin;


    int k3 = 0;
    for(auto it = originLst.begin(); it != originLst.end(); ++it)
    {
        if(k3 == 0) { origin.first = it->cast<double>();}
        if(k3 == 1) { origin.second = it->cast<double>();}
        k3++;
    }







    py::buffer_info xs_info = xs.request();
    auto xs_ptr = static_cast<double *>(xs_info.ptr);

    int r = xs_info.shape[0];
    int c = xs_info.shape[1];
    int n = 1;
    for (auto r: xs_info.shape) {
      n *= r;
    }





    std::vector<point_t> paths_pt;
    point_t pt_gps;
    point_t tmp;

    for(int k1 = 0; k1 < r; k1++) {
       
            // std::cout << xs_ptr[k1*c + k2] << " ";
            tmp.first = xs_ptr[k1*c];
            tmp.second = xs_ptr[k1*c + 1];


            pt_gps = meters_to_gps_coordinates(tmp, origin); 
            // std::cout << "( " << tmp.first << " , " << tmp.second << " )" << "-->" << "( " << pt_gps.first << " , " << pt_gps.second << " )" << std::endl;


            paths_pt.emplace_back(pt_gps.first, pt_gps.second);
        
        //std::cout << std::endl;
    }

    // std::cout << "-------path points-------"<< std::endl;
    int p_tot = 0;
    for (const auto &p: paths_pt) {
            if(isVerbose){
                std::cout << p.first << ", " << p.second << std::endl;}
            p_tot++;
        }

   //std::cout << "Number 0f paths: " << best_paths.size() << std::endl;
    py::array_t<double> paths = py::array_t<double>({p_tot, 2});
    py::buffer_info info_path = paths.request();
    auto ptr_paths = static_cast<double *>(info_path.ptr);

    int kk1 = 0;


    for (const auto &p: paths_pt) {
        //std::cout << p.x << ", " << p.y << std::endl;
        // auto lat_lon_p = meters_to_gps_coordinates({p.first, p.second}, algorithm_config.lat_lon_origin);

        ptr_paths[kk1*c] = p.first;
        ptr_paths[kk1*c+1] = p.second;
        kk1++;

    }
    
    return paths;






    }




    

py::array_t<double> util_meters_to_gps_coordinates(const py::list point1, const py::list originLst); 

py::array_t<double> util_meters_to_gps_coordinates(const py::list point1, const py::list originLst) {

        point_t p;
        point_t origin;

        double pa[2];
        double orga[2];

        int k1 = 0;
        for(auto it = point1.begin(); it != point1.end(); ++it)
        {
            // p.first = it->cast<double>();
            pa[k1] = it->cast<double>();

            //std::cout << it->cast<double>() << std::endl;

            k1++;
        }

        int k2 = 0;
        for(auto it = originLst.begin(); it != originLst.end(); ++it)
        {
            // p.first = it->cast<double>();
            orga[k2] = it->cast<double>();

            // std::cout << it->cast<double>() << std::endl;

            k2++;
        }

        p.first = pa[0];
        p.second = pa[1];
        origin.first = orga[0];
        origin.second = orga[1];
        point_t pt_gps = meters_to_gps_coordinates(p, origin);


        py::array_t<double> paths = py::array_t<double>({1, 2});
        py::buffer_info info_path = paths.request();
        auto ptr_paths = static_cast<double *>(info_path.ptr);

        ptr_paths[0] = pt_gps.first;
        ptr_paths[1] = pt_gps.second;

        return paths;







}



double util_distance_between_points(const py::list point1, const py::list point2, const py::list originLst); 


double util_distance_between_points(const py::list point1, const py::list point2, const py::list originLst) {

        point_t pt1;
        point_t pt2;
        point_t origin;


        // double pt1a[2];
        // double pt2a[2];
        // double orga[2];


        int k1 = 0;
        for(auto it = point1.begin(); it != point1.end(); ++it)
        {
            // p.first = it->cast<double>();
            // pt1a[k1] = it->cast<double>();

            if(k1 == 0) { pt1.first = it->cast<double>();}
            if(k1 == 1) { pt1.second = it->cast<double>();}

            k1++;
        }

        int k2 = 0;
        for(auto it = point2.begin(); it != point2.end(); ++it)
        {
            // p.first = it->cast<double>();
            // pt2a[k2] = it->cast<double>();

            //std::cout << k2 << " : " << it->cast<double>() << std::endl;
            if(k2 == 0) { pt2.first = it->cast<double>();}
            if(k2 == 1) { pt2.second = it->cast<double>();}

            k2++;
        }
        // std::cout << "pt2: " << pt2.first << " , " << pt2.second << std::endl;

        int k3 = 0;
        for(auto it = originLst.begin(); it != originLst.end(); ++it)
        {
            // p.first = it->cast<double>();
            // orga[k2] = it->cast<double>();

            if(k3 == 0) { origin.first = it->cast<double>();}
            if(k3 == 1) { origin.second = it->cast<double>();}
            k3++;
        }
        
        // std::cout << "point1: " << point1[0] << std::endl;


        // pt1.first = pt1a[0];
        // pt1.second = pt1a[1];
        // pt2.first = pt2a[0];
        // pt2.second = pt2a[1];
        // origin.first = orga[0];
        // origin.second = orga[1];
        // std::cout << "pt1: " << pt1.first << " , " << pt1.second << std::endl;

        point_t pt1_m = gps_coordinates_to_meters(pt1, origin);
        // std::cout << "pt1_m: " << pt1_m.first << " , " << pt1_m.second << std::endl;
        point_t pt2_m = gps_coordinates_to_meters(pt2, origin);
        // std::cout << "pt2_m: " << pt2_m.first << " , " << pt2_m.second << std::endl;

        double dist = distance_between_points(pt1_m, pt2_m);

        return dist;



}





// TODO: test the intersection parameters 

py::array_t<double> util_segment_segment_intersection(const py::list segment1, const py::list segment2, const py::list originLst); 

py::array_t<double> util_segment_segment_intersection(const py::list segment1, const py::list segment2, const py::list originLst) {

        point_t pt1;
        point_t pt2;

        segment_t st1;
        segment_t st2;
        point_t origin;


        int k3 = 0;
        for(auto it = originLst.begin(); it != originLst.end(); ++it)
        {

            if(k3 == 0) { origin.first = it->cast<double>();}
            if(k3 == 1) { origin.second = it->cast<double>();}
            k3++;
        }


        int k1 = 0;
        for(auto it = segment1.begin(); it != segment1.end(); ++it)
        {


            if(k1 == 0) { pt1.first = it->cast<double>();}
            if(k1 == 1) { pt1.second = it->cast<double>();}
            if(k1 == 2) { pt2.first = it->cast<double>();}
            if(k1 == 3) { pt2.second = it->cast<double>();}

            k1++;
        }

        st1.first = gps_coordinates_to_meters(pt1, origin);
        st1.second = gps_coordinates_to_meters(pt2, origin);


        int k2 = 0;
        for(auto it = segment2.begin(); it != segment2.end(); ++it)
        {

            if(k2 == 0) { pt1.first = it->cast<double>();}
            if(k2 == 1) { pt1.second = it->cast<double>();}
            if(k2 == 2) { pt2.first = it->cast<double>();}
            if(k2 == 3) { pt2.second = it->cast<double>();}

            k2++;
        }
        st2.first = gps_coordinates_to_meters(pt1, origin);
        st2.second = gps_coordinates_to_meters(pt2, origin);

        auto pt_m = segment_segment_intersection(st1, st2);




        point_t pt_gps = meters_to_gps_coordinates(pt_m, origin);


        py::array_t<double> paths = py::array_t<double>({1, 2});
        py::buffer_info info_path = paths.request();
        auto ptr_paths = static_cast<double *>(info_path.ptr);

        ptr_paths[0] = pt_gps.first;
        ptr_paths[1] = pt_gps.second;

        return paths;







}



 



bool util_Is_segment_segment_intersect(const py::list segment1, const py::list segment2, const py::list originLst); 

bool util_Is_segment_segment_intersect(const py::list segment1, const py::list segment2, const py::list originLst) {

        point_t pt1;
        point_t pt2;

        segment_t st1;
        segment_t st2;
        point_t origin;


        int k3 = 0;
        for(auto it = originLst.begin(); it != originLst.end(); ++it)
        {

            if(k3 == 0) { origin.first = it->cast<double>();}
            if(k3 == 1) { origin.second = it->cast<double>();}
            k3++;
        }


        int k1 = 0;
        for(auto it = segment1.begin(); it != segment1.end(); ++it)
        {


            if(k1 == 0) { pt1.first = it->cast<double>();}
            if(k1 == 1) { pt1.second = it->cast<double>();}
            if(k1 == 2) { pt2.first = it->cast<double>();}
            if(k1 == 3) { pt2.second = it->cast<double>();}

            k1++;
        }

        st1.first = gps_coordinates_to_meters(pt1, origin);
        st1.second = gps_coordinates_to_meters(pt2, origin);


        int k2 = 0;
        for(auto it = segment2.begin(); it != segment2.end(); ++it)
        {

            if(k2 == 0) { pt1.first = it->cast<double>();}
            if(k2 == 1) { pt1.second = it->cast<double>();}
            if(k2 == 2) { pt2.first = it->cast<double>();}
            if(k2 == 3) { pt2.second = it->cast<double>();}

            k2++;
        }
        st2.first = gps_coordinates_to_meters(pt1, origin);
        st2.second = gps_coordinates_to_meters(pt2, origin);

        bool pt_m = segments_intersect(st1, st2);





        return pt_m;







}






double util_segment_angle(const py::list segment1, const py::list originLst); 

double util_segment_angle(const py::list segment1, const py::list originLst) {

        point_t pt1;
        point_t pt2;

        segment_t st1;
        point_t origin;


        int k3 = 0;
        for(auto it = originLst.begin(); it != originLst.end(); ++it)
        {

            if(k3 == 0) { origin.first = it->cast<double>();}
            if(k3 == 1) { origin.second = it->cast<double>();}
            k3++;
        }


        int k1 = 0;
        for(auto it = segment1.begin(); it != segment1.end(); ++it)
        {


            if(k1 == 0) { pt1.first = it->cast<double>();}
            if(k1 == 1) { pt1.second = it->cast<double>();}
            if(k1 == 2) { pt2.first = it->cast<double>();}
            if(k1 == 3) { pt2.second = it->cast<double>();}

            k1++;
        }

        st1.first = gps_coordinates_to_meters(pt1, origin);
        st1.second = gps_coordinates_to_meters(pt2, origin);



        double pt_m = get_segment_rotation(st1);





        return pt_m;







}






py::array_t<double> util_segment_vertical_line_intersection(const py::list segment1, const py::list originLst, double d); 

py::array_t<double> util_segment_vertical_line_intersection(const py::list segment1, const py::list originLst, double d) {

        point_t pt1;
        point_t pt2;

        segment_t st1;
        point_t origin;


        int k3 = 0;
        for(auto it = originLst.begin(); it != originLst.end(); ++it)
        {

            if(k3 == 0) { origin.first = it->cast<double>();}
            if(k3 == 1) { origin.second = it->cast<double>();}
            k3++;
        }


        int k1 = 0;
        for(auto it = segment1.begin(); it != segment1.end(); ++it)
        {


            if(k1 == 0) { pt1.first = it->cast<double>();}
            if(k1 == 1) { pt1.second = it->cast<double>();}
            if(k1 == 2) { pt2.first = it->cast<double>();}
            if(k1 == 3) { pt2.second = it->cast<double>();}

            k1++;
        }

        st1.first = gps_coordinates_to_meters(pt1, origin);
        st1.second = gps_coordinates_to_meters(pt2, origin);



        auto pt_m = segment_vertical_line_intersection(st1, d);




        point_t pt_gps = meters_to_gps_coordinates(pt_m, origin);


        py::array_t<double> paths = py::array_t<double>({1, 2});
        py::buffer_info info_path = paths.request();
        auto ptr_paths = static_cast<double *>(info_path.ptr);

        ptr_paths[0] = pt_gps.first;
        ptr_paths[1] = pt_gps.second;

        return paths;







}




double  util_angle_between_vectors(const py::list point1, const py::list point2, const py::list originLst);
double  util_angle_between_vectors(const py::list point1, const py::list point2, const py::list originLst) {

        point_t pt1;
        point_t pt2;
        point_t origin;




        int k1 = 0;
        for(auto it = point1.begin(); it != point1.end(); ++it)
        {

            if(k1 == 0) { pt1.first = it->cast<double>();}
            if(k1 == 1) { pt1.second = it->cast<double>();}

            k1++;
        }

        int k2 = 0;
        for(auto it = point2.begin(); it != point2.end(); ++it)
        {
            if(k2 == 0) { pt2.first = it->cast<double>();}
            if(k2 == 1) { pt2.second = it->cast<double>();}

            k2++;
        }
        // std::cout << "pt2: " << pt2.first << " , " << pt2.second << std::endl;

        int k3 = 0;
        for(auto it = originLst.begin(); it != originLst.end(); ++it)
        {

            if(k3 == 0) { origin.first = it->cast<double>();}
            if(k3 == 1) { origin.second = it->cast<double>();}
            k3++;
        }
        
         auto ang = angle_between_vectors(pt1, pt2, origin);


       return ang;


}



py::array_t<double>  util_rotate_point(const py::list point1, double angle, const py::list originLst);
py::array_t<double>  util_rotate_point(const py::list point1, double angle, const py::list originLst) {

        point_t pt1;
        point_t origin;




        int k1 = 0;
        for(auto it = point1.begin(); it != point1.end(); ++it)
        {

            if(k1 == 0) { pt1.first = it->cast<double>();}
            if(k1 == 1) { pt1.second = it->cast<double>();}

            k1++;
        }


        int k3 = 0;
        for(auto it = originLst.begin(); it != originLst.end(); ++it)
        {

            if(k3 == 0) { origin.first = it->cast<double>();}
            if(k3 == 1) { origin.second = it->cast<double>();}
            k3++;
        }
        
        auto pt_m = rotate_point(pt1, angle);




        point_t pt_gps = meters_to_gps_coordinates(pt_m, origin);


        py::array_t<double> paths = py::array_t<double>({1, 2});
        py::buffer_info info_path = paths.request();
        auto ptr_paths = static_cast<double *>(info_path.ptr);

        ptr_paths[0] = pt_gps.first;
        ptr_paths[1] = pt_gps.second;

        return paths;


}






py::array_t<double> util_poly_decomposition(py::array xs, double start_x, double start_y, int decomp_type,  const py::list no_fly_files);

py::array_t<double> util_poly_decomposition(py::array xs, double start_x, double start_y, int decomp_type,  const py::list no_fly_files) {

    bool isVerbose = false;
    std::pair<double, double> lat_lon_origin;
    bool ispoints_in_lat_lon = true;
    lat_lon_origin.first = start_x;
    lat_lon_origin.second = start_y;
    

    int k1 = 0;

    for(auto it = no_fly_files.begin(); it != no_fly_files.end(); ++it)
        {

            // std::cout << it->cast<std::string>() << std::endl;

            k1++;
        }

    if(isVerbose){

        if(k1 == 0) {
            std::cout << "No no fly zones" << std::endl;
        }

    }







    py::buffer_info xs_info = xs.request();
    auto xs_ptr = static_cast<double *>(xs_info.ptr);

    int r = xs_info.shape[0];
    int c = xs_info.shape[1];
    if(isVerbose){
        std::cout << "Polygon array:" << std::endl;

        std::cout << "size: " << r << ", " << c << std::endl;}
    int n = 1;
    for (auto r: xs_info.shape) {
      n *= r;
    }

    if(isVerbose){
        for(int k1 = 0; k1 < r; k1++) {
            for(int k2 = 0; k2 < c; k2++) {
                std::cout << xs_ptr[k1*c + k2] << " ";
            }
            std::cout << std::endl;
        }}









    std::vector<point_t> fly_zone;

   
    for(int k1 = 0; k1 < r; k1++) {
       
            // std::cout << xs_ptr[k1*c + k2] << " ";
            fly_zone.emplace_back(xs_ptr[k1*c + 1], xs_ptr[k1*c]);
        
        //std::cout << std::endl;
    }

    // Make sure that the first point is always the same as the last one
    if (not fly_zone.empty() and fly_zone[0] != fly_zone[fly_zone.size() - 1]) {
        fly_zone.push_back(fly_zone[0]);
    }




     if (fly_zone.empty()) {
        std::cout << "Error: fly zone points file is either empty or of wrong format" << std::endl;
        // return -1;
    }

    if(isVerbose){

        std::cout << "Fly zone: " << std::endl;
        std::cout << "-------Input polygon--------" << std::endl;
        // std::cout << typeid(fly_zone).name() << '\n';


        for (const auto &p: fly_zone) {
            std::cout << p.first << ", " << p.second << std::endl;
        }
    }
    std::vector<std::string> no_fly_zone_points_files;

    for(auto it = no_fly_files.begin(); it != no_fly_files.end(); ++it)
        {
            no_fly_zone_points_files.emplace_back(it->cast<std::string>());

            // std::cout << it->cast<std::string>() << std::endl;

        }


    // bool pathCalcfailed = false;
    // bool pathCalcSucss = true;
    

    std::vector<std::vector<point_t>> no_fly_zones;
    for (const auto &s: no_fly_zone_points_files) {
        auto no_fly_zone = read_points_from_csv(s);
        if (no_fly_zone.empty()) {
            std::cout << "Error: no fly zone file " << s << " is either empty or of a wrong format" << std::endl;
            //return -1;
        }
        no_fly_zones.push_back(no_fly_zone);
    }


    // Create a logger to log everything directly into stdout
    auto shared_logger = std::make_shared<loggers::SimpleLogger>();
    //EnergyCalculator energy_calculator{algorithm_config.energy_calculator_config, shared_logger};
    //std::cout << "Energy calculator created. Optimal speed: " << energy_calculator.get_optimal_speed() << std::endl;

    // Initialize polygon and transform all the point into meters
    MapPolygon polygon;
    if (ispoints_in_lat_lon) {
        polygon = MapPolygon(fly_zone, no_fly_zones, lat_lon_origin);
    } else {
        polygon = MapPolygon(fly_zone, no_fly_zones);
    }


    // double angle = 0;
    // double wall_distance = sweeping_step / 2;
    // bool start_up = true;
    // algorithm_config.decomposition_type 

    decomposition_type_t decomposition_method;
    if(decomp_type == 0) { decomposition_method = TRAPEZOIDAL_DECOMPOSITION;}    
    if(decomp_type == 1) { decomposition_method = BOUSTROPHEDON_DECOMPOSITION;}    
    if(decomp_type == 2) { decomposition_method = BOUSTROPHEDON_WITH_CONVEX_POLYGONS;}    



    std::vector<MapPolygon> polygons_decomposed;
    polygons_decomposed = trapezoidal_decomposition(polygon,
                                                    static_cast<decomposition_type_t>(decomposition_method));

    // std::vector<point_t> paths_pt;

    int tot_decomp = 0;
    int num_pts = 0;
    for (auto &p: polygons_decomposed) 
        {

            auto paths_pt = p.get_all_points();

            std::cout << "------------" << tot_decomp << "-------------" << std::endl;
            for (const auto &p: paths_pt) { 
                auto tmp = meters_to_gps_coordinates(p, lat_lon_origin);
                std::cout << tmp.first << ", " << tmp.second << std::endl;
                num_pts++;

            }

            tot_decomp++;

        }

    


    // int num_paths = best_paths.size();


    //std::cout << "Number 0f paths: " << best_paths.size() << std::endl;
    py::array_t<double> paths = py::array_t<double>({num_pts + tot_decomp, 2});
    py::buffer_info info_path = paths.request();
    auto ptr_paths = static_cast<double *>(info_path.ptr);


    int kk1 = 0;
    // int c = 2;
    for (auto &p: polygons_decomposed) {
        auto paths_pt = p.get_all_points();


        ptr_paths[kk1*c] = 0.0;
        ptr_paths[kk1*c+1] = 0.0;
        kk1++;

        for (const auto &p: paths_pt) { 

            auto tmp = meters_to_gps_coordinates(p, lat_lon_origin);

            ptr_paths[kk1*c] = tmp.first;
            ptr_paths[kk1*c+1] = tmp.second;
            kk1++;

        }





    }

    return paths;





    }




























PYBIND11_MODULE(mCpp, m) {
    m.doc() = R"pbdoc(
        Pybind11 example plugin
        -----------------------

        .. currentmodule:: cmake_example

        .. autosummary::
           :toctree: _generate

           add
           subtract
    )pbdoc";

    m.def("add", &add, R"pbdoc(
        Add two numbers

        Some other explanation about the add function.
    )pbdoc");

    m.def("subtract", [](int i, int j) { return i - j; }, R"pbdoc(
        Subtract two numbers

        Some other explanation about the subtract function.
    )pbdoc");
    m.def("mCpp", &mCpp, R"pbdoc(
        mCpp : 

            1. poly_array -> [(long, lat),.....]
            2. start_x ->> lat, start_y ->> long
            3. All no fly files in "lat, long".
    )pbdoc");
    m.def("Cpp", &Cpp, R"pbdoc(
        Cpp : 

            1. poly_array -> [(long, lat),.....]
            2. start_x ->> lat, start_y ->> long
            3. All no fly files in "lat, long".
    )pbdoc");
    m.def("Cpp_nfz", &Cpp_nfz, R"pbdoc(
        Cpp : 

            1. poly_array -> [(long, lat),.....]
            2. start_x ->> lat, start_y ->> long
            3. All no fly files in "lat, long".
    )pbdoc");
    m.def("util_meters_to_gps_coordinates", &util_meters_to_gps_coordinates, R"pbdoc(
        meters_to_gps_coordinates : 

            1. list -> [(lat, long),.....]
    )pbdoc");
    m.def("util_distance_between_points", &util_distance_between_points, R"pbdoc(
        util_distance_between_points : 

            1. point1, const py::list point2, const py::list originLst
    )pbdoc");
    m.def("array_gps_to_meters", &array_gps_to_meters, R"pbdoc(
        array_gps_to_meters : 

            1. array long, lat
            2.list -> [(lat, long),.....]
    )pbdoc");
    m.def("array_meters_to_gps", &array_meters_to_gps, R"pbdoc(
        array_meters_to_gps : 

            1. array long, lat
            2.list -> [(lat, long),.....]
    )pbdoc");
    m.def("correct_lines", &correct_lines, R"pbdoc(
        correct_lines : 

            1. array long, lat
            2.list -> [(lat, long),.....]
    )pbdoc");
    m.def("util_segment_segment_intersection", &util_segment_segment_intersection, R"pbdoc(
        util_segment_segment_intersection : 

            1. segment lat1, long1, lat2, long2
            2. orginlist -> [(lat, long),.....]
    )pbdoc");
    m.def("util_Is_segment_segment_intersect", &util_Is_segment_segment_intersect, R"pbdoc(
        util_Is_segment_segment_intersect : 

            1. segment lat1, long1, lat2, long2
            2. orginlist -> [(lat, long),.....]
    )pbdoc");
    m.def("util_segment_angle", &util_segment_angle, R"pbdoc(
        util_segment_angle : 

            1. segment lat1, long1, lat2, long2
            2. orginlist -> [(lat, long),.....]
    )pbdoc");
    m.def("util_segment_vertical_line_intersection", &util_segment_vertical_line_intersection, R"pbdoc(
        util_segment_vertical_line_intersection : 

            1. segment lat1, long1, lat2, long2
            2. orginlist -> [(lat, long),.....]
    )pbdoc");
    m.def("util_angle_between_vectors", &util_angle_between_vectors, R"pbdoc(
        util_angle_between_vectors : 

            1. point lat1, long1, lat2, long2
            2. orginlist -> [(lat, long),.....]
    )pbdoc");
    m.def("util_rotate_point", &util_rotate_point, R"pbdoc(
        util_rotate_point : 
            point1 (lat, lon), double angle, list originLst

    )pbdoc");
    m.def("util_poly_decomposition", &util_poly_decomposition, R"pbdoc(
        util_rotate_point : 
            point1 (lat, lon), double angle, list originLst

    )pbdoc");



    py::class_<Drone>(m, "Drone")
        .def(py::init<const std::string &>())
        .def("setName", &Drone::setName)
        .def("getName", &Drone::getName);


    m.attr("__version__") = "0.0.1";

}
