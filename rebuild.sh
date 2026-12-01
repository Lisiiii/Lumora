#! /bin/zsh

cd ./build 
rm -rf *
cmake ..
make -j