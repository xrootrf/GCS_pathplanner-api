
sudo apt-get install -y python3 python3-dev python3-pip gcc
sudo apt-get install -y gdal-bin libgdal-dev
python3 -m pip install GDAL
python3 -m pip install numpy >=1.20
python3 -m pip install --user scipy matplotlib pandas sympy nose geojson area jupyterlab notebook
python3 -m pip install --user tqdm Flask flask-cors
python3 -m pip install --user tqdm scikit-learn geopy shapely
sudo apt-get -y install cmake
python3 -m pip install geopandas
python3 -m pip install seaborn


python3 mup_api_server.py

