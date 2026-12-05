"""nx_probe.py -- 连上开着的 NX，打印通道与 op 标定矩阵。"""
import sys
from nxai.nx_kernel import probe

if __name__ == "__main__":
    port = int(sys.argv[1]) if len(sys.argv) > 1 else None
    print(probe(port=port))
