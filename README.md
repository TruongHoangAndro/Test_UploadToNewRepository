# MECA500-PLC-Python
The python script for the Robot Clean project. It acts as a bridge between TwinCAT 3 and the MECA500. This must run on startup of the PLC.

*ADS_Server.py is the file that is run on the PLC and trialRun.ipynb can be used to manually test functions of ADS_Server.py

# Setup for ADS_Server.py
1. Install Python on the Beckhoff (use install from this [link]([url](https://www.python.org/downloads/release/python-3810/)) for Win 7 or from Windows store for Win 10)
2. Install mecademicpy package on Beckhoff ([link]([url](https://docs.google.com/document/d/1vjNKMNqhuhueWJy3Lw08l0aDeuBe3k8iRD-Qo_lETTo/edit?tab=t.8ccpd1rdjvk1)))
3. Copy ADS_Server.py into the startup folder for Windows so it is run on startup
4. Ensure the TwinCAT code has all the required variables so the script can find them in TwinCAT's memory. The list of all the variable can be found [here]([url](https://docs.google.com/document/d/1vjNKMNqhuhueWJy3Lw08l0aDeuBe3k8iRD-Qo_lETTo/edit?tab=t.cn77ohic6z85)).
       - The variable sPythonCmd is used to send a command to python. When you write "connect" into sPythonCmd, the connect command is run on python and then sPythonCmd is automatically cleared.
       - All other inputs and output variables must exist even if they are not used (ex: TargetX, pin_length, robot_error_code, robot_gripper_open)

# Setup for trialRun.ipynb
1. Install VSCode on a computer
2. Install Python from the Windows store or from online
3. Configure your ethernet port ([Link]([url](https://docs.google.com/document/d/1vjNKMNqhuhueWJy3Lw08l0aDeuBe3k8iRD-Qo_lETTo/edit?tab=t.l5iqg7c1b75b)))
4. Install the mecademicpy package (Follow the instructions [here]([url](https://github.com/Mecademic/mecademicpy)))
5. VSCode will prompt to install JupiterNotebook. Say yes
6. Then you can run the blocks