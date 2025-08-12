sudo docker build -t mcpp_server:latest .
sudo docker rm mcpp_server1
sudo docker run -v $(pwd):/usr/local/workspace --net=host --name mcpp_server1 -it mcpp_server:latest
