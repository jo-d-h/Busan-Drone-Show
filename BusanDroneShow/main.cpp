#include "App.h"
#include <exception>
#include <iostream>
int main(int argc, char *argv[])
{
    try
    {
        App::Run(argc, argv);
        return 0;
    }
    catch (const std::exception &e)
    {
        std::cerr << "Error: " << e.what() << "\n";
        return 1;
    }
}
