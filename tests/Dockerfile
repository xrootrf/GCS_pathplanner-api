# FROM nvidia/cuda
FROM ubuntu:22.04
# FROM osgeo/gdal

RUN apt-get update && apt-get install -y
RUN apt-get upgrade -y
RUN apt-get install software-properties-common -y
RUN apt-get install build-essential cmake pkg-config -y
RUN apt-get install libyaml-cpp-dev -y



# Install gstreamer and opencv dependencies
# RUN DEBIAN_FRONTEND=noninteractive TZ=Etc/UTC apt-get -y install tzdata
RUN \
	DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends tzdata

RUN apt-get install -y python3 python3-dev python3-pip gcc  

RUN add-apt-repository ppa:ubuntugis/ppa && apt-get update
RUN apt-get install -y gdal-bin libgdal-dev
ARG CPLUS_INCLUDE_PATH=/usr/include/gdal
ARG C_INCLUDE_PATH=/usr/include/gdal
RUN python3 -m pip install GDAL

RUN python3 -m pip install numpy >=1.20

RUN python3 -m pip install --user scipy matplotlib pandas sympy nose geojson area jupyterlab notebook
RUN python3 -m pip install --user tqdm Flask flask-cors seaborn geopandas
RUN apt-get install -y git

# just for testing
RUN apt-get -y install nano net-tools netcat




# setup python




RUN python3 -m pip install --user tqdm scikit-learn geopy shapely

RUN apt-get install -y build-essential libssl-dev wget

RUN apt-get -y install cmake

WORKDIR /usr/local/workspace
EXPOSE 4444
# ENTRYPOINT  python3 -m notebook --ip 0.0.0.0 --port 4444 --no-browser --allow-root
# ENTRYPOINT  python3 api_server.py

ENTRYPOINT  python3 mup_api_server.py

