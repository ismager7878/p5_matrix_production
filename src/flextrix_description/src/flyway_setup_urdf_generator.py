from pmclib import pmc_commands as pmc
from pmclib import pmc_types as pm
import os 


#Get pmc ip env
is_connected = False
pmc_ip = os.getenv("PMC_IP_ADDRESS", "")

if(pmc_ip == ""):
    print("PMC_IP_ADDRESS env not set, defaulting to localhost")
    is_connected = pmc.auto_search_and_connect_to_pmc()
else:
    is_connected = pmc.connect_to_specific_pmc(pmc_ip)
    
if(not is_connected):
    print("Could not connect to PMC, please check your connection and try again")
    exit(1)
    
save_config = pmc.save_pmc_config_xml_file("/home/ws/src/flextrix_description/config/pmc_config.xml")

return_status = pm.PMCRTN(save_config)
print("status:" + str(return_status))