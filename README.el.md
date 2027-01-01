# DarkHorizon Animations

118 RPG animations για ανθρώπινο χαρακτήρα: κίνηση, σπαθί, μεγάλο σπαθί, διπλές λεπίδες, δόρυ, τόξο, ασπίδα, μαγεία, πυρσός, φανάρι, χτυπήματα, θάνατοι, NPC και εχθροί.

**[Παίξε κάθε κίνηση στον browser σου](https://darkhorizonproject.com/animations/)**, στο [DarkHorizon Project](https://darkhorizonproject.com/).

**Ελεύθερα για κάθε χρήση.** Ό,τι φτιάχτηκε για αυτό το πακέτο δίνεται με άδεια [CC0 1.0](LICENSE): χρησιμοποίησέ το, άλλαξέ το, πούλησε ό,τι φτιάξεις με αυτό. Δεν χρειάζεται αναφορά. Το ένα script για το Blender, `src/check_motion.py`, δίνεται και με [GNU GPL 3 ή νεότερη](LICENSES/GPL-3.0-or-later.txt), ό,τι προτιμάς.

Οι κινήσεις βασίζονται στις CC0 βιβλιοθήκες της Quaternius, περασμένες στο γυναικείο mannequin.

## Τι περιέχει

- `export/fbx/`: ένα FBX για κάθε κίνηση, μαζί με τον χαρακτήρα
- `export/DarkHorizon.glb`: ο χαρακτήρας με όλες τις κινήσεις σε ένα αρχείο
- `export/catalog.json`: ονόματα, κατηγορίες, καρέ και ποιες κινήσεις επαναλαμβάνονται
- `source/DarkHorizon.blend`: το αρχείο του Blender
- `viewer/`: προβολή στον browser με δοκιμαστικά όπλα

## Προβολή

Τρέξε το `START.bat` (χρειάζεται Python και σύνδεση στο internet) και άνοιξε το http://127.0.0.1:8765/viewer/

## Όπλα

Τα FBX και το GLB έχουν μόνο τον χαρακτήρα. Τα όπλα τα σχεδιάζει ο viewer. Στη μηχανή σου βάζεις δικά σου όπλα στα κόκαλα `hand_r` και `hand_l`. Η ακριβής θέση για το καθένα είναι στο `viewer/app.js`.

## Προέλευση

Mannequin και αρχικές κινήσεις: [Quaternius](https://quaternius.com), Universal Animation Library και Universal Animation Library 2, Standard, CC0 1.0. Οι άδειές τους είναι στον φάκελο `source/`.
