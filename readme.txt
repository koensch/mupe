- use a linux machine as your development platform
- install C developemnt tools (if not already present on your linux machine)
- install Visual Studio Code as development tool (or any other of your preference)
- install git on your development machine
- use your account on github to access the mupe project on github (not yet publicly available)
- check that your github is authorized on the computer you are using:   ssh -T git@github.com
- select the directory where you want the mupe project to be:           cd ~/workspace/
- install NMEA2000 project (clone from github):                         git clone https://github.com/ttlappalainen/NMEA2000
    - observe that the directory ~/workspace/NMEA2000 exist             ls -l
    - install cmake                                                     sudo apt install cmake
                                                                        cmake --version
    - compile NMEA2000 project:                                         cd NMEA2000
                                                                        cmake
                                                                        make
                                                                        ctest -V
- install mupe project (clone from github):                             git clone https://github.com/koensch/mupe
    - install cJSON project :                                               sudo apt-get -y install libcjson-dev
    - install SSL development tools:                                        sudo apt-get -y install libssl-dev
- observe that the directory ~/workspace/mupe exist                     ls -l
- compile mupe project:                                                 make -B
- observe executable 'app' to be created:                               ls -l
- observe the following directory structure exists
project/
├── Makefile
├── config.json
├── main.c
├── config.h
├── config.c
├── logger.h
├── logger.c
├── app_state.h
├── app_state.c
├── serial.h
├── serial.c
├── ethernet.h
├── ethernet.c
├── timer.h
├── timer.c
├── webserver.h
├── webserver.c
├── nmea2000.h
└── nmea2000.c
- check that the config.json uses the correct serial port, select "readonly" mode 
- start application							./app
- to observer output trace:						tail -f marine_gateway.log
- check status of your source files after making changes		git status
- check changes in the source files					git diff
- remove uncommitted changes						git restore {filename}
- add changes to your staging						git add *.h *.c
- commit changes to your repository					git commit -m {description}
- publish commits to repository						git push
- rename a file in the repo						git mv {existingname} {newname}
