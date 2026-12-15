"""
=====================================================================================
  ÉTAPE 1 : CLONAGE DE PILOTE (behavioral cloning), en NumPy pur
=====================================================================================

Idée : on fait rouler le pilote CLASSIQUE (pilote.py) en enregistrant, à chaque scan,
ce qu'il voit (les 360 distances du lidar) et ce qu'il décide (braquage, vitesse).
On apprend ensuite à un réseau de neurones à IMITER ces décisions : c'est de
l'apprentissage SUPERVISÉ (régression), entrée = scan, sortie = commande.

    scan (360 distances)  ──▶  [ réseau de neurones ]  ──▶  (braquage, vitesse)

Le réseau (MLP, « perceptron multicouche ») :

    x (360)  ──Dense + ReLU──▶  h (128)  ──Dense──▶  z (2)  ──tanh──▶  y (2) dans [-1, 1]

    h = relu(x @ W0 + b0)          z = h @ W1 + b1          y = tanh(z)
    braquage = y[0] * 0.35 rad     vitesse = y[1] * 3.0 m/s

Tout est écrit avec NumPy (produits matriciels) : pas de TensorFlow / PyTorch, le même
code tourne sur le PC et sur la voiture. Les poids sont rangés dans un fichier .npz
(w0, b0, w1, b1), le MÊME format que l'export Keras du notebook.

Utilisation (dans le conteneur, depuis student_ws) :
    # 1. enregistrer des données : pilote classique + « enregistrer: true » (config/pilote.yaml)
    covapsy sim piste_officielle_obstacles   # quelques tours, Ctrl+C -> ia/donnees_<date>.pkl
    covapsy sim epingle                      # une autre piste -> un AUTRE fichier
    # 2. entraîner le clone sur TOUS les fichiers du dossier (ou une liste de .pkl)
    ros2 run covapsy_pilote cloner ia/ -o ia/poids_mlp.npz
    # 3. conduire avec le clone : « mode_intelligent: true » dans config/pilote.yaml
    # 4. DAgger (À FAIRE : le clone seul se perd vite, voir ci-dessous) : laisser
    #    « enregistrer: true » avec « mode_intelligent: true », refaire les 3 pistes,
    #    puis ré-entraîner sur tout le dossier (étape 2). Recommencer 2 ou 3 fois.

Pourquoi DAgger ? Le clone ne voit que des situations où le pilote classique conduisait
bien. À la moindre erreur, il arrive dans une situation JAMAIS vue, et se trompe encore
plus (« dérive de distribution ») : sur nos essais, le clone seul s'arrêtait au bout d'un
mètre. DAgger enregistre justement ces situations, avec la bonne réponse du pilote
classique : après 1 ou 2 itérations, le clone fait le tour comme lui.

Le fichier se lit dans l'ordre : PRÉTRAITEMENT -> RÉSEAU -> DONNÉES -> ENTRAÎNEMENT.
=====================================================================================
"""
import argparse
import glob
import math
import os
import pickle

import numpy as np

# ---------------------------------------------------------------------------------------
# PRÉTRAITEMENT : LE MÊME à l'entraînement et dans le nœud (sinon le réseau est perdu !)
# ---------------------------------------------------------------------------------------
N_RAYONS = 360                     # entrées du réseau : 1 distance par degré
PORTEE = 4.0                       # m : au-delà, la distance ne change plus rien
ECHELLE_CMD = np.array([0.35, 3.0])   # (braquage max en rad, vitesse max en m/s)
GRILLE = np.linspace(-math.pi, math.pi, N_RAYONS, endpoint=False)   # angles d'entrée


def scan_vers_entree(angles, distances):
    """Scan (angles croissants, distances) -> vecteur (360,) dans [0, 1].

    On ré-échantillonne sur une grille fixe de 360 angles (si le lidar perd des points,
    le réseau reçoit quand même 360 valeurs, toujours dans le même ordre), on sature
    à PORTEE puis on divise par PORTEE.
    """
    a = np.asarray(angles, dtype=np.float64)
    d = np.minimum(np.asarray(distances, dtype=np.float64), PORTEE)
    if a.size != N_RAYONS:
        d = np.interp(GRILLE, a, d, period=2 * math.pi)
    return d / PORTEE


def commande_vers_sortie(braquage, vitesse):
    """Commande réelle -> sortie normalisée dans [-1, 1] (cible du réseau)."""
    return np.array([braquage, vitesse], dtype=np.float64) / ECHELLE_CMD


def sortie_vers_commande(y):
    """Sortie normalisée (2,) -> (vitesse m/s, braquage rad), dans l'ordre de pilote.py."""
    y = np.clip(np.asarray(y, dtype=np.float64).reshape(-1), -1.0, 1.0)
    return float(y[1] * ECHELLE_CMD[1]), float(y[0] * ECHELLE_CMD[0])


# ---------------------------------------------------------------------------------------
# RÉSEAU : un MLP à une couche cachée, propagation avant ET arrière écrites à la main
# ---------------------------------------------------------------------------------------
class MLP:
    """x (n_entrees) -> ReLU (n_caches) -> z (n_sorties), sortie LINÉAIRE.

    La fonction de sortie (tanh pour la commande, rien pour la valeur V(s) de l'A2C)
    est appliquée à l'extérieur : le même code sert au clone, à l'acteur et au critique.
    """

    def __init__(self, n_entrees=N_RAYONS, n_caches=128, n_sorties=2, graine=0):
        rng = np.random.default_rng(graine)
        # initialisation « He » : garde des activations d'amplitude raisonnable avec ReLU
        self.w0 = rng.normal(0.0, math.sqrt(2.0 / n_entrees), (n_entrees, n_caches))
        self.b0 = np.zeros(n_caches)
        self.w1 = rng.normal(0.0, math.sqrt(1.0 / n_caches), (n_caches, n_sorties)) * 0.1
        self.b1 = np.zeros(n_sorties)
        self.adam = None            # mémoire de l'optimiseur, créée au 1er pas

    # --- noms des paramètres, dans un ordre fixe (sauvegarde, Adam) ---
    NOMS = ('w0', 'b0', 'w1', 'b1')

    def forward(self, x):
        """x (batch, n_entrees) -> z (batch, n_sorties). Garde ce qu'il faut pour backward."""
        x = np.atleast_2d(np.asarray(x, dtype=np.float64))
        a0 = x @ self.w0 + self.b0           # pré-activation de la couche cachée
        h = np.maximum(a0, 0.0)              # ReLU
        z = h @ self.w1 + self.b1
        self.cache = (x, a0, h)
        return z

    def backward(self, dz):
        """dz = dPerte/dz (batch, n_sorties) -> gradients {nom: dPerte/dparamètre}.

        Règle de la chaîne, couche par couche, en remontant (« rétropropagation ») :
            z = h @ W1 + b1   =>  dW1 = hᵀ dz      db1 = Σ dz      dh = dz W1ᵀ
            h = relu(a0)      =>  da0 = dh si a0 > 0, sinon 0
            a0 = x @ W0 + b0  =>  dW0 = xᵀ da0     db0 = Σ da0
        """
        x, a0, h = self.cache
        grads = {'w1': h.T @ dz, 'b1': dz.sum(axis=0)}
        da0 = (dz @ self.w1.T) * (a0 > 0)
        grads['w0'] = x.T @ da0
        grads['b0'] = da0.sum(axis=0)
        return grads

    def pas_sgd(self, grads, lr=1e-4, clip=1.0):
        """Descente de gradient simple : paramètre <- paramètre − lr × gradient.

        Le pas est proportionnel au gradient : un signal faible (avantage proche de 0)
        bouge peu les poids. C'est ce que l'on veut pour l'acteur de l'A2C.
        """
        norme = math.sqrt(sum(float(np.sum(g * g)) for g in grads.values()))
        f = min(1.0, clip / (norme + 1e-12)) if clip is not None else 1.0
        for k in self.NOMS:
            setattr(self, k, getattr(self, k) - lr * f * grads[k])

    def pas_adam(self, grads, lr=1e-3, beta1=0.9, beta2=0.999, eps=1e-8, clip=1.0):
        """Un pas de descente de gradient « Adam » (moyennes glissantes des gradients).

        clip : on limite la norme totale du gradient (évite les « coups » trop forts,
        surtout utile en apprentissage par renforcement où les gradients sont bruités).
        """
        norme = math.sqrt(sum(float(np.sum(g * g)) for g in grads.values()))
        if clip is not None and norme > clip:
            grads = {k: g * (clip / norme) for k, g in grads.items()}
        if self.adam is None:
            self.adam = {'t': 0}
            for k in self.NOMS:                  # (moyenne m, moyenne v) par paramètre
                self.adam[k] = (np.zeros_like(getattr(self, k)), np.zeros_like(getattr(self, k)))
        self.adam['t'] += 1
        t = self.adam['t']
        for k in self.NOMS:
            m, v = self.adam[k]
            m = beta1 * m + (1 - beta1) * grads[k]
            v = beta2 * v + (1 - beta2) * grads[k] ** 2
            self.adam[k] = (m, v)
            m_hat, v_hat = m / (1 - beta1 ** t), v / (1 - beta2 ** t)
            setattr(self, k, getattr(self, k) - lr * m_hat / (np.sqrt(v_hat) + eps))

    # --- sauvegarde au format du notebook : w0, b0, w1, b1 ---
    def sauver(self, chemin):
        os.makedirs(os.path.dirname(os.path.abspath(chemin)), exist_ok=True)
        with open(chemin + '.tmp', 'wb') as f:        # écrire à côté puis renommer :
            np.savez(f, **{k: getattr(self, k) for k in self.NOMS})
        os.replace(chemin + '.tmp', chemin)           # jamais de fichier à moitié écrit

    @classmethod
    def charger(cls, chemin):
        p = np.load(chemin)
        assert len(p.files) == 4, 'ce MLP a 1 couche cachée : w0, b0, w1, b1 attendus'
        m = cls(p['w0'].shape[0], p['w0'].shape[1], p['w1'].shape[1])
        for k in cls.NOMS:
            setattr(m, k, p[k].astype(np.float64))
        return m


class PiloteClone:
    """Le clone prêt à conduire : scan -> (vitesse, braquage). Utilisé par pilote.py."""

    def __init__(self, chemin_poids):
        self.reseau = MLP.charger(chemin_poids)

    def predict(self, x):
        """x (batch, 360) normalisé -> y (batch, 2) dans [-1, 1] (comme Keras)."""
        return np.tanh(self.reseau.forward(x))

    def conduire(self, angles, distances):
        y = self.predict(scan_vers_entree(angles, distances))
        return sortie_vers_commande(y[0])


# ---------------------------------------------------------------------------------------
# DONNÉES : le fichier .pkl écrit par pilote.py (paramètre « enregistrer »)
# ---------------------------------------------------------------------------------------
def charger_donnees(chemin, seulement_course=True):
    """Fichier .pkl -> (X (N, 360), Y (N, 2)).

    Ne garde que les scans pris en course (état RACING = 1) : sur la grille de départ
    ou en marche arrière, la commande n'a rien à voir avec ce que l'on veut imiter.
    """
    with open(chemin, 'rb') as f:
        data = pickle.load(f)
    n = len(data['pilote_angle'])
    garder = [i for i in range(n)
              if not seulement_course or int(data['pilote_etat'][i]) == 1]
    X = np.array([scan_vers_entree(data['scan_angle'][i], data['scan_distance'][i])
                  for i in garder])
    Y = np.array([commande_vers_sortie(data['pilote_angle'][i], data['pilote_vitesse'][i])
                  for i in garder])
    return X, Y


# ---------------------------------------------------------------------------------------
# ENTRAÎNEMENT : minimiser l'erreur quadratique entre le clone et le pilote classique
# ---------------------------------------------------------------------------------------
def entrainer(X, Y, n_caches=128, epoques=200, taille_lot=64, lr=1e-3, part_test=0.2,
              graine=0, afficher=True):
    """Régression : perte = moyenne de (tanh(z) - y)².  Renvoie (réseau, historique).

    Gradient de la perte par rapport à z (ce que l'on donne à backward) :
        dPerte/dy = 2 (y_pred - y) / N        et   dy/dz = 1 - tanh(z)²
    """
    rng = np.random.default_rng(graine)
    ordre = rng.permutation(len(X))
    n_test = int(len(X) * part_test)
    test, app = ordre[:n_test], ordre[n_test:]
    reseau = MLP(X.shape[1], n_caches, Y.shape[1], graine=graine)
    historique = {'apprentissage': [], 'test': []}

    def perte(idx):
        return float(np.mean((np.tanh(reseau.forward(X[idx])) - Y[idx]) ** 2))

    for ep in range(epoques):
        rng.shuffle(app)
        for debut in range(0, len(app), taille_lot):
            lot = app[debut:debut + taille_lot]
            y_pred = np.tanh(reseau.forward(X[lot]))
            dy = 2.0 * (y_pred - Y[lot]) / y_pred.size
            dz = dy * (1.0 - y_pred ** 2)
            reseau.pas_adam(reseau.backward(dz), lr=lr, clip=None)
        historique['apprentissage'].append(perte(app))
        historique['test'].append(perte(test) if n_test else float('nan'))
        if afficher and (ep % 10 == 0 or ep == epoques - 1):
            print(f'époque {ep:4d}  perte apprentissage {historique["apprentissage"][-1]:.5f}'
                  f'  perte test {historique["test"][-1]:.5f}')
    return reseau, historique


def chemin_ws(nom):
    """Chemin relatif -> dans student_ws, comme le nœud pilote (où qu'on soit)."""
    if os.path.isabs(nom) or os.path.exists(nom):
        return nom
    return os.path.join(os.environ.get('COVAPSY_STUDENT_WS', os.getcwd()), nom)


def main():
    ap = argparse.ArgumentParser(description='Clonage du pilote classique (NumPy pur)')
    ap.add_argument('donnees', nargs='+',
                    help='fichiers .pkl enregistrés par pilote.py, ou dossiers (tous leurs .pkl)')
    ap.add_argument('-o', '--poids', default='ia/poids_mlp.npz', help='fichier .npz produit')
    ap.add_argument('--epoques', type=int, default=200)
    ap.add_argument('--caches', type=int, default=128, help='neurones de la couche cachée')
    ap.add_argument('--lr', type=float, default=1e-3)
    args = ap.parse_args()
    args.donnees = [chemin_ws(d) for d in args.donnees]
    args.poids = chemin_ws(args.poids)

    fichiers = []
    for d in args.donnees:
        if os.path.isdir(d):
            fichiers += sorted(glob.glob(os.path.join(d, '*.pkl')))
        elif os.path.isfile(d):
            fichiers.append(d)
        else:
            ap.error(f'introuvable : {d}')
    if not fichiers:
        ap.error('aucun fichier .pkl trouvé')
    Xs, Ys = [], []
    for f in fichiers:                      # on CUMULE toutes les pistes enregistrées
        X, Y = charger_donnees(f)
        print(f'  {f} : {len(X)} exemples')
        Xs.append(X)
        Ys.append(Y)
    X, Y = np.concatenate(Xs), np.concatenate(Ys)
    print(f'{len(X)} exemples en course au total, entrée {X.shape[1]}, sortie {Y.shape[1]}')
    reseau, _ = entrainer(X, Y, n_caches=args.caches, epoques=args.epoques, lr=args.lr)
    reseau.sauver(args.poids)
    print(f'poids enregistrés : {args.poids}')


if __name__ == '__main__':
    main()
