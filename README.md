# mCpp

sudo apt-get install build-essential cmake pkg-config 

sudo apt-get install libyaml-cpp-dev


PYBIND11:

git clone https://github.com/pybind/pybind11.git

python3 -m pip install pytest


cd pybind11

mkdir build

cd build

cmake ..

make check -j 4

python3 setup.py bdist_wheel
 
