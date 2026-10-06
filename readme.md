## Planar Motor Setup - Linux

### Install Wine & Winetricks

#### Ubuntu

```bash
$ sudo dpkg --add-architecture i386
$ sudo wget -O /etc/apt/keyrings/winehq-archive.key https://dl.winehq.org/wine-builds/winehq.key
$ sudo wget -NP /etc/apt/sources.list.d/ https://dl.winehq.org/wine-builds/ubuntu/dists/noble/winehq-noble.sources

$ sudo apt update
$ sudo apt install --install-recommends winehq-stable
$ sudo apt install winetricks
```

#### Arch

```bash
$ sudo pacman -Sy wine winetricks
```


### Setup Winetricks

**NOTE:** During winetrick setups you'll receive installation popups like you would on windows. Follow the onscreen instructions when prompted.

```bash
$ winetricks corefont
#Wait for install and complete on screen instructions
$ winetricks dotnet472
#Wait for install and complete on screen instructions, this one takes a while.
```

### Download Planar Motor Tool and Simulation Tool

The newest version of ***Planar Motor Tool*** can be downloaded form Planar Motors own site [here](https://docs.planarmotor.com/tech-portal/downloads)

The newest version on ***Planar Motor Simulation Tool*** can be found [here](https://www.br-automation.com/en/downloads/mechatronic-systems/acopos-6d/planar-motor-simulation-tool/)

After downloaded please extract the files to a known location

### Install PMT and PMST with Wine
After extraction you should have two folders:

---
- /known/path/PlanarMotorSimulatorV[VERSION]
  - setup.exe
  - SimulationInstaller.msi
- /known/path/PMTool[VERSION]
  - setup.exe
  - PlanarMotorTool.msi
---

#### PMST Installation
```bash
$ wine /known/path/PlanarMotorSimulatorV[VERSION]/setup.exe
#Wait for install and complete on screen instructions
```

#### PMT Installation
```bash
$ wine /known/path/PMTool[VERSION]/PlanarMotorTool.msi
#Wait for install and complete on screen instructions
```
**NOTE:** For PMT we use the .msi file and NOT .exe, the .exe will fail since that will try to install .NET dependencies already install with winetricks

### Launching PMT and PMST

As for launching the programs, shortcuts should already have been created for the individual application, if not they can be launched manually be executing the with wine in a terminal

```bash
$ wine /home/[USER]/.wine/drive_c/Program\ Files/Planar\ Motor\ Inc/Planar\ Motor\ Simulator/Virtual\ PMC\ UI.exe
```

```bash
$ wine /home/[USER]/.wine/drive_c/Program Files\ (x86)/Planar\ Motor\ Inc/Planar\ Motor\ Tool/PMT.exe
```
