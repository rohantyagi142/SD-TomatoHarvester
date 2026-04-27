from interface.th_interface import TH_Interface
from interface.th_serial import TH_Serial
from interface.th_cam import TH_Cam
from interface.th_visuals import TH_Visuals
from interface.th_model import TH_Model

if __name__ == "__main__":
    with (
        TH_Visuals("Tomato Harvester") as visual,
        TH_Cam() as cam,
        TH_Model("interface/model_weights.pt") as model,
        TH_Serial("/dev/ttyACM1") as serial
    ):
        # interface.input_loop()
        interface: TH_Interface = TH_Interface(
            visual,
            cam,
            model,
            serial,
        )
        interface.start_input_thread()
        interface.controller_loop()