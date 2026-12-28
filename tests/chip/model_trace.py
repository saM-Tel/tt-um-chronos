import importlib.util
import traceback

log_path = "tests/chip/model_trace.log"
try:
    spec = importlib.util.spec_from_file_location("chronos_model", "sw/model.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    model = mod.Model()
    model.reset()
    with open(log_path, "w") as log:
        for cycle, given in enumerate(mod.inputs(1, 5000)):
            out = model.step(given)
            if 4950 <= cycle <= 4990:
                line = (
                    f"cycle={cycle} ui={given['ui_in']:02x} widx={model.word_idx} "
                    f"bit={model.bit_cnt} region={model.cmd_region} addr={model.cur_addr:03x} "
                    f"next={model.next_tx_word:04x} shift={model.tx_shift:04x} "
                    f"miso={model.miso} out={out['uo_out']:02x} "
                    f"sck_prev={model.sck_prev} ui_s2={model.ui_s2:02x}"
                )
                log.write(line + "\n")
                print("TRACE " + line)
except Exception:
    print("ERROR\n" + traceback.format_exc())
    raise
