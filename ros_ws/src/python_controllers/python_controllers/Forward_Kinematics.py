import numpy as np 


Twb = np.array([[-1, 0, 0, 0],
                [ 0,-1, 0, 0],
                [ 0, 0, 1, 0],
                [ 0, 0, 0, 1]])

Tbs_fixed = np.array([[1, 0, 0,  0     ],
                      [0, 1, 0, -0.0452],
                      [0, 0, 1,  0.0165],
                      [0, 0, 0,  1     ]])

Tsu_fixed = np.array([[0, 0, -1,  0     ],
                      [0, 1, 0, -0.0306],
                      [1, 0, 0,  0.1025],
                      [0, 0, 0,  1     ]])

Tul_fixed = np.array([[1, 0, 0,  0.11257      ],
                      [0, 1, 0,  -0.028],
                      [0, 0, 1, 0  ],
                      [0, 0, 0,  1      ]])

Tlw_fixed = np.array([[0, -1, 0,  0.0052],
                      [1, 0,  0, -0.1349],
                      [0, 0,  1,  0     ],
                      [0, 0,  0,  1     ]])

Twg_fixed = np.array([[0, 0, -1, -0.0601],
                      [0, 1,  0,  0     ],
                      [1, 0,  0,  0     ],
                      [0, 0,  0,  1     ]])

# ---------- rotation ----------
def rotz(theta):
    c, s = np.cos(theta), np.sin(theta)
    return np.array([
        [c,-s,0,0],
        [s, c,0,0],
        [0, 0,1,0],
        [0, 0,0,1]
    ])

# ---------- FK ----------
def fk(theta):
    Twb = Twb
    Tbs = Twb @ (Tbs_fixed @ rotz(theta[0]))
    Tsu = Tbs @ (Tsu_fixed @ rotz(theta[1]))
    Tul = Tsu @ (Tul_fixed @ rotz(theta[2]))
    Tlw = Tul @ (Tlw_fixed @ rotz(theta[3]))
    Twg = Tlw @ (Twg_fixed @ rotz(theta[4]))
    Tfin = Twg

    position = Tfin[:3, 3]
    rotation = Tfin[:3,:3]
    T = [Twb, Tbs, Tsu, Tul, Tlw, Twg, Tfin]
    
    return position, rotation, T



