# LinearRail_Misumi

Python control of a Misumi linear rail driven by an **E-RME linear servo drive (EtherCAT type)**,
using [pysoem](https://github.com/bnjmnp/pysoem) (SOEM EtherCAT master).

## Requirements
- Windows + [Npcap](https://npcap.com) installed with **"WinPcap API-compatible Mode"**
- Python 3.14+, `pip install -r requirements.txt`
- A dedicated Ethernet port connected to the drive's **CN3 (IN)** port

## Usage
```bash
python main.py adapters                      # find the adapter name (\Device\NPF_{...})
python main.py info  "<ifname>"              # status, position, unit settings
python main.py home  "<ifname>" --method 35  # 35: current position becomes 0 (no motion)
python main.py move  "<ifname>" 10000        # absolute move (user units)
python main.py move  "<ifname>" -5000 --relative --velocity 5000
python main.py reset "<ifname>"              # clear fault
```

## Notes
- Drive runs in **Free Run** mode; Profile Position (PP, mode 1) and Homing (HM, mode 6) are used.
- PDO mapping (set at startup): RxPDO 1600h = 6040h, 607Ah, 6060h / TxPDO 1A00h = 603Fh, 6041h, 6061h, 6064h, 606Ch.
- Default user unit: 10000 units per motor revolution (6091h = 1/1, 6092h:01 = 10000).
- Reference manual: `E-RME.pdf` (chapter 5 CiA 402, chapter 6 EtherCAT).
