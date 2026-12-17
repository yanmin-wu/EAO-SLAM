// Headless EAO-SLAM demo driver (replication helper, not part of the original code).
//
// Same processing loop as Examples/Monocular/mono_tum.cc, plus:
//   * an optional frame limit (EAO_MAX_FRAMES),
//   * outputs written to the directory given by EAO_OUT_DIR (default: current dir),
//   * a dump of the final object map (objects.txt) using the same filter as the
//     map viewer (MapDrawer::DrawObject): >= 5 2D observations (except mode NA),
//     >= 10 object map points, not erased as an outlier.
//
// Usage (from the repository root, which holds data/ and Vocabulary/):
//   eao_demo <None|iForest|LineAndiForest|NA|IoU|NP|EAO|Full> <path_to_tum_fr3_long_office>

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <unistd.h>
#include <vector>

#include <opencv2/core/core.hpp>
#include <opencv2/highgui/highgui.hpp>

#include <System.h>
#include <Object.h>

using namespace std;

static void LoadImages(const string &strFile, vector<string> &vstrImageFilenames,
                       vector<double> &vTimestamps)
{
    ifstream f(strFile.c_str());
    string s;
    while (getline(f, s))
    {
        if (s.empty() || s[0] == '#')
            continue;
        stringstream ss(s);
        double t;
        string sRGB;
        ss >> t >> sRGB;
        vTimestamps.push_back(t);
        vstrImageFilenames.push_back(sRGB);
    }
}

int main(int argc, char **argv)
{
    if (argc != 3)
    {
        cerr << "Usage: eao_demo <mode> <path_to_tum_fr3_long_office>" << endl;
        return 1;
    }
    const string mode(argv[1]);
    const string seqDir(argv[2]);
    const char *outEnv = getenv("EAO_OUT_DIR");
    const string outDir = outEnv ? string(outEnv) : string(".");

    const string strFile = (mode == "Full") ? "./data/rgb_full_demo.txt" : "./data/rgb_seq_pose.txt";

    vector<string> vstrImageFilenames;
    vector<double> vTimestamps;
    LoadImages(strFile, vstrImageFilenames, vTimestamps);
    int nImages = static_cast<int>(vstrImageFilenames.size());
    const char *maxEnv = getenv("EAO_MAX_FRAMES");
    if (maxEnv && atoi(maxEnv) > 0 && atoi(maxEnv) < nImages)
        nImages = atoi(maxEnv);

    ORB_SLAM2::System SLAM("Vocabulary/ORBvoc.bin", "Examples/Monocular/TUM3.yaml", mode,
                           ORB_SLAM2::System::MONOCULAR, true);

    cout << "[demo] mode " << mode << ", frames " << nImages << " from " << strFile << endl;

    vector<float> vTimesTrack(nImages, 0.f);
    int nTracked = 0;
    for (int ni = 0; ni < nImages; ni++)
    {
        cv::Mat im = cv::imread(seqDir + "/" + vstrImageFilenames[ni], CV_LOAD_IMAGE_UNCHANGED);
        if (im.empty())
        {
            cerr << "[demo] failed to load " << seqDir << "/" << vstrImageFilenames[ni] << endl;
            return 1;
        }
        const double tframe = vTimestamps[ni];
        auto t1 = std::chrono::steady_clock::now();
        cv::Mat Tcw = SLAM.TrackMonocular(im, tframe);
        auto t2 = std::chrono::steady_clock::now();
        if (!Tcw.empty())
            nTracked++;
        const double ttrack = std::chrono::duration_cast<std::chrono::duration<double> >(t2 - t1).count();
        vTimesTrack[ni] = static_cast<float>(ttrack);

        double T = 0;
        if (ni < nImages - 1)
            T = vTimestamps[ni + 1] - tframe;
        else if (ni > 0)
            T = tframe - vTimestamps[ni - 1];
        if (ttrack < T)
            usleep(static_cast<useconds_t>((T - ttrack) * 1e6));
        if (ni % 100 == 0)
            cout << "[demo] frame " << ni << "/" << nImages << ", tracked so far " << nTracked << endl;
    }

    SLAM.Shutdown();

    sort(vTimesTrack.begin(), vTimesTrack.end());
    float total = 0;
    for (float t : vTimesTrack)
        total += t;
    cout << "[demo] median tracking time: " << vTimesTrack[nImages / 2] << " s, mean: " << total / nImages << " s" << endl;
    cout << "[demo] frames with a pose: " << nTracked << "/" << nImages << endl;

    SLAM.SaveKeyFrameTrajectoryTUM(outDir + "/KeyFrameTrajectory.txt");

    ORB_SLAM2::Map *pMap = SLAM.GetMap();
    cout << "[demo] keyframes: " << pMap->KeyFramesInMap() << ", map points: " << pMap->MapPointsInMap() << endl;

    vector<ORB_SLAM2::Object_Map *> vObjs = pMap->GetObjects();
    ofstream fo((outDir + "/objects.txt").c_str());
    fo << "# id class n_obs n_points cx cy cz length width height yaw" << endl;
    fo << fixed << setprecision(4);
    int nGood = 0;
    for (ORB_SLAM2::Object_Map *Obj : vObjs)
    {
        if ((Obj->mObjectFrame.size() < 5) && (mode != "NA"))
            continue;
        if ((Obj->mvpMapObjectMappoints.size() < 10) || Obj->bBadErase)
            continue;
        const ORB_SLAM2::Cuboid3D &c = Obj->mCuboid3D;
        fo << nGood << " " << Obj->mnClass << " " << Obj->mObjectFrame.size() << " "
           << Obj->mvpMapObjectMappoints.size() << " "
           << c.cuboidCenter[0] << " " << c.cuboidCenter[1] << " " << c.cuboidCenter[2] << " "
           << c.lenth << " " << c.width << " " << c.height << " " << c.rotY << endl;
        nGood++;
    }
    cout << "[demo] object candidates: " << vObjs.size() << ", objects kept in map: " << nGood << endl;
    return 0;
}
