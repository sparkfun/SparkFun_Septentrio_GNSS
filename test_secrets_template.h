// Template for the private NTRIP credentials used by Utils/test_examples.py
//
// Copy this file to test_secrets.h (in the same folder) and enter your own details in the copy.
// (Utils/test_examples.py creates test_secrets.h from this template if it does not exist.)
// test_secrets.h is in .gitignore and .dockerignore, so your credentials are never committed or copied into a Docker image.
// Do not enter your credentials in this template: it is committed to the repo.
//
// Utils/test_examples.py passes test_secrets.h to the Docker build with --secret. It replaces the NTRIPExample1_NTRIPClient
// secrets.h for the compile only. The format is the same as the example's secrets.h.

// Your WiFi credentials
const char ssid[] = "yourSSID";
const char password[] = "yourPassword";

// RTK2go works well and is free: http://rtk2go.com
const char casterHost[] = "rtk2go.com";
const uint16_t casterPort = 2101;
const char casterUser[] = "myEmail@test.com"; // User must provide their own email address to use RTK2go
const char casterUserPW[] = "";
const char mountPoint[] = "yourMountPoint"; // The mount point you want to get data from. Choose one near you
