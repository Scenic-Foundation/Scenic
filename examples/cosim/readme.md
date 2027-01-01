# To run the CoSimulator
 Start by opening and running both CARLA and METS-R 

# Setting up METSR:   
1. Create a virtual env `python -m venv metsr_venv`
2. Run `git clone clone https://github.com/umnilab/METS-R_HPC`
3. Create an instance of METSR sim. An example template for this is provided in `run_blank.py`. Please note this template should be run inside the top level METS-R folder.

For METSR specific details please review its documentation: https://umnilab.github.io/METS-R_doc/`.

# Setting up CARLA:
1. Ensure CARLA is open an running on your desktop

For CARLA specific details please review the CARLA examples folder or its documentation: https://carla.readthedocs.io/en/latest/python_api/.

# Finally to run the scenic program first ensure
- The `globalParameter address` set at the top of your Scenic program matches your current IP address to allow Scenic to connect to CARLA
- The `globalParameter map` set at the top of your Scenic program provides the path to the corresponding `xodr` map you would like to run
- Ensure that this parameter matches the configuration file used to spin up METSR (this can be viewed inside `run_blank.py`.
- The `globalParameter xml_map` matches provides the path to the corresponding `xml` map. 
        `xml` map files can be generated from the provided sumo file found in `assets\maps\CARLA` using the command noted at the end of this file

Now the simulator can be started running the following command: `scenic [your_file.scenic] --simulate --2d`  
 
In order to run cosimulation using both METSR and Carla the user needs to supply both a SUMO and openDrive file.
To generate the associated SUMO file from an opendrive file run the following command: 

```netconvert --opendrive-files example.xodr --output-file example.net.xml --geometry.min-radius.fix --geometry.remove --opendrive.curve-resolution 1 --opendrive.import-all-lanes --output.original-names --tls.guess-signals --tls.discard-simple --tls.join```

# Watching a simulation
Nothing is rendered by default. Three global parameters change this:
- `render_carla` opens a window with the view of a camera behind the ego.
- `render_metsr` streams all the traffic to [METS-R Vis](https://engineering.purdue.edu/HSEES/METSRVis/), a map viewer which runs in the browser. A link which opens the map and selects the ego is printed when the simulation starts; the simulation does not wait for the viewer.
- `render` turns on both, whatever the values of the other two.

They can be set in the Scenic program (e.g. `param render_metsr = True`), or when running it, where they must be 1 or 0 since Scenic reads `False` as text: `scenic [your_file.scenic] --simulate --2d --param render_metsr 1`

The browser must run on the same machine as Scenic, or have the port of the stream (`metsr_viz_port`, 8080 by default) forwarded to it. It may ask for permission to connect to devices on the local network, which the viewer needs.

# Driving the ego with a PCLA agent
[PCLA](https://github.com/MasoudJTehrani/PCLA) provides pretrained driving agents. `pcla.scenic` lets one drive the ego:
1. Install PCLA and Scenic in the same environment, and download the weights of the agent, following PCLA's README.
2. Set `PCLA_ROOT` (or the `globalParameter pcla_root`) to PCLA's folder.
3. Start METSR with 0.05 s ticks (`sim_step_size` in its configuration). Scenic cannot detect a different value.
4. Run `scenic examples/cosim/pcla.scenic --simulate --2d --param agent carl_carl_0`

Only the ego can be driven by an agent, and `timestep` and `simTimestep` must both be 0.05.
